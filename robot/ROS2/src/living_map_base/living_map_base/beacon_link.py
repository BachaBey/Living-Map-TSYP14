"""Robot side of the beacon network (docs/protocol/frame-format.md), on the Raspberry Pi.

Talks to the robot ESP32 through base_bridge: lines out on /esp32_tx, radio lines in on /esp32_rx
(protocol in robot/Firmware/base_controller/base_controller.ino).

Both roles
  - O lines (GO_TRIGGER for this robot) -> /mission (std_msgs/String, JSON {"mission", "target"}).
  - F lines (EVENT_BEACON frames heard: beacon rebroadcasts, PEB-Inside brief) -> /beacon_trail
    (JSON): every known beacon with its position in the local frame, rebuilt by chaining the
    FORWARD / TURN primitives from PEB-Inside (report section 8), and its last signal strength.
  - /battery_percent (std_msgs/Float32) -> H line, sent in the 10 s heartbeat.

Writer (role:=writer)
  - Records the path since the last beacon (map -> base_link, the SLAM map starts at PEB-Inside
    with the robot facing inside, so map = local frame) and turns it into primitives.
  - Drops a beacon on an event (/writer_event, std_msgs/String "<event_type> [value]": 1 gas,
    2 fire, 3 victim alive, 4 victim unresponsive) or when the link weakens: smoothed RSSI of the
    last beacon (before the first one: of any relay, PEB-Inside included) below rssi_threshold,
    or nothing heard for silence_s. It keeps reserve_for_events beacons for events.
  - Drop = L line (the ESP32 loads the EVENT_BEACON frame into the next beacon of the magazine,
    selected by its MAC), then B (the rack pushes it out) once the beacon answers "load ok".
  - The magazine is the list of beacon MACs in drop order (parameter magazine). After reloading
    the magazine publish std_msgs/Empty on /magazine_reloaded.

Demo / small test area (config/beacon_link_demo.yaml)
  - max_spacing: also drop a connectivity beacon every max_spacing metres of travel (in a small room
    the signal never gets weak). require_ack: false drops without waiting for the beacon's LOAD_ACK
    (beacons not flashed or not listed); magazine_size then stands for the beacon list.
  - Events also arrive over UDP (event_udp_port, default 5005) from the camera script running on
    the Pi outside the container: "<event_type> [value]" drops an event beacon, "hold <s>" stops
    the robot that long (/hold, base_bridge) so the camera can assess a victim.
  - The same event type seen again within event_min_distance metres of an earlier one, or within
    event_cooldown_s seconds, is ignored (the camera reports a victim many times).

Executor (role:=executor)
  - /mission_done (std_msgs/UInt8, seq of the event handled) -> D line: STATUS_UPDATE 0x03.
  - Uses /beacon_trail to follow the beacons in drop order.
"""

import json
import math
import os
import socket
import threading
import time

import rclpy
import rclpy.time
from rclpy.node import Node
from std_msgs.msg import Empty, Float32, String, UInt8
from tf2_ros import Buffer, TransformListener

FT_EVENT_BEACON = 0x01
PRIM_FORWARD, PRIM_TURN = 0, 1
EVENT_NAMES = {0: 'connectivity', 1: 'gas', 2: 'fire', 3: 'victim alive', 4: 'victim unresponsive', 5: 'robot down'}


def xor(data):
    x = 0
    for b in data:
        x ^= b
    return x


def decode_event_beacon(frame):
    """EVENT_BEACON bytes -> dict, None if invalid."""
    if len(frame) < 14 or frame[0] != FT_EVENT_BEACON or xor(frame[:-1]) != frame[-1]:
        return None
    n = frame[12]
    if len(frame) != 14 + 2 * n:
        return None
    prims = [(frame[13 + 2 * k], frame[14 + 2 * k]) for k in range(n)]
    prims = [(t, m - 256 if t == PRIM_TURN and m > 127 else m) for t, m in prims]
    return {
        'origin': frame[1], 'msg_id': frame[2] << 8 | frame[3], 'seq': frame[5],
        't_s': int.from_bytes(frame[6:10], 'big'), 'type': frame[10], 'value': frame[11],
        'prims': prims,
    }


def apply_primitives(x, y, heading, prims):
    """Chain primitives from (x, y, heading): FORWARD cm, TURN deg counter-clockwise."""
    for t, m in prims:
        if t == PRIM_TURN:
            heading += math.radians(m)
        else:
            x += m / 100.0 * math.cos(heading)
            y += m / 100.0 * math.sin(heading)
    return x, y, heading


def simplify(points, eps):
    """Ramer-Douglas-Peucker polyline simplification."""
    if len(points) < 3:
        return list(points)
    (x0, y0), (x1, y1) = points[0], points[-1]
    dx, dy = x1 - x0, y1 - y0
    norm = math.hypot(dx, dy) or 1e-9
    worst, index = 0.0, 0
    for k in range(1, len(points) - 1):
        px, py = points[k]
        d = abs(dy * (px - x0) - dx * (py - y0)) / norm if math.hypot(dx, dy) > 1e-9 else math.hypot(px - x0, py - y0)
        if d > worst:
            worst, index = d, k
    if worst <= eps:
        return [points[0], points[-1]]
    return simplify(points[:index + 1], eps)[:-1] + simplify(points[index:], eps)


def to_primitives(start, heading, points):
    """Polyline from start -> primitives, with the heading carried over from the previous beacon.
    Returns (primitives, end position, end heading), both rebuilt from the rounded primitives so
    rounding errors do not pile up from beacon to beacon."""
    prims = []
    x, y = start
    for px, py in points:
        dist = math.hypot(px - x, py - y)
        if dist < 0.02:
            continue
        a = math.atan2(py - y, px - x)
        turn = round(math.degrees(math.atan2(math.sin(a - heading), math.cos(a - heading))))
        leg = []
        while turn:
            step = max(-127, min(127, turn))
            leg.append((PRIM_TURN, step))
            turn -= step
        cm = round(dist * 100)
        while cm > 0:
            step = min(255, cm)
            leg.append((PRIM_FORWARD, step))
            cm -= step
        prims += leg
        x, y, heading = apply_primitives(x, y, heading, leg)
    return prims, (x, y), heading


class BeaconLink(Node):

    def __init__(self):
        super().__init__('beacon_link')
        self.role = self.declare_parameter('role', 'writer').value
        self.magazine = list(self.declare_parameter('magazine', ['']).value)
        self.magazine = [m.replace(':', '').upper() for m in self.magazine if m]
        self.reserve = self.declare_parameter('reserve_for_events', 2).value
        self.rssi_threshold = self.declare_parameter('rssi_threshold', -80.0).value
        self.silence_s = self.declare_parameter('silence_s', 6.0).value
        self.min_spacing = self.declare_parameter('min_spacing', 1.0).value
        self.load_timeout = self.declare_parameter('load_timeout', 5.0).value
        self.max_spacing = self.declare_parameter('max_spacing', 0.0).value      # 0 = RSSI only
        self.require_ack = self.declare_parameter('require_ack', True).value
        magazine_size = self.declare_parameter('magazine_size', 0).value
        if not self.magazine and not self.require_ack:
            self.magazine = ['000000000000'] * magazine_size   # beacons without a known MAC
        self.event_cooldown = self.declare_parameter('event_cooldown_s', 30.0).value
        self.event_min_distance = self.declare_parameter('event_min_distance', 1.0).value
        udp_port = self.declare_parameter('event_udp_port', 5005).value
        reset_on_start = self.declare_parameter('reset_on_start', False).value
        self.state_file = os.path.expanduser(
            self.declare_parameter('state_file', '~/.living_map/beacon_link.json').value)

        self.tx = self.create_publisher(String, 'esp32_tx', 50)
        self.mission_pub = self.create_publisher(String, 'mission', 10)
        self.trail_pub = self.create_publisher(String, 'beacon_trail', 10)
        self.create_subscription(String, 'esp32_rx', self.on_rx, 100)
        self.create_subscription(Float32, 'battery_percent', self.on_battery, 10)

        self.beacons = {}       # (origin, msg_id) -> decoded frame + mac + rssi
        self.rssi = {}          # sender mac -> (smoothed rssi, time heard)
        self.trail_dirty = False
        self.create_timer(1.0, self.publish_trail)

        if self.role == 'writer':
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.load_state()
            self.events_seen = []    # (type, x, y, time) of the events already marked
            self.hold_pub = self.create_publisher(Float32, 'hold', 10)
            if reset_on_start:
                self.next_index = 0
                self.start_run()
            if udp_port:
                threading.Thread(target=self.udp_loop, args=(udp_port,), daemon=True).start()
            self.waypoints = []
            self.pending = None      # event waiting to be dropped: (type, value)
            self.loading = None      # {'mac', 'started', 'frame_args'}
            self.weak_since = None
            self.mission_start = time.time()
            self.create_subscription(String, 'writer_event', self.on_event, 10)
            self.create_subscription(Empty, 'magazine_reloaded', self.on_reloaded, 10)
            self.create_timer(0.2, self.writer_step)
            self.get_logger().info(f'Writer beacon link: {len(self.magazine)} beacons in the magazine, '
                                   f'next {self.next_index}, seq {self.seq}')
        else:
            self.create_subscription(UInt8, 'mission_done', self.on_mission_done, 10)

    # ---------- state kept across restarts (Writer) ----------

    def load_state(self):
        try:
            with open(self.state_file) as f:
                st = json.load(f)
        except (OSError, ValueError):
            st = {}
        self.next_index = st.get('next_index', 0)
        self.seq = st.get('seq', 0)
        self.anchor = tuple(st.get('anchor', (0.0, 0.0)))   # last beacon (rebuilt from primitives)
        self.heading = st.get('heading', 0.0)                # heading of the chain at the last beacon
        self.last_mac = st.get('last_mac')

    def save_state(self):
        os.makedirs(os.path.dirname(self.state_file), exist_ok=True)
        with open(self.state_file, 'w') as f:
            json.dump({'next_index': self.next_index, 'seq': self.seq, 'anchor': self.anchor,
                       'heading': self.heading, 'last_mac': self.last_mac}, f)

    # ---------- radio lines from the ESP32 ----------

    def send(self, line):
        self.tx.publish(String(data=line))

    def on_battery(self, msg):
        self.send(f'H {int(max(0, min(100, msg.data)))}')

    def on_mission_done(self, msg):
        self.send(f'D {msg.data}')

    def heard(self, mac, rssi):
        old = self.rssi.get(mac)
        smooth = rssi if old is None or time.time() - old[1] > 5 else 0.7 * old[0] + 0.3 * rssi
        self.rssi[mac] = (smooth, time.time())

    def on_rx(self, msg):
        parts = msg.data.split()
        if not parts:
            return
        if parts[0] == 'O' and len(parts) >= 3:
            mission, target = int(parts[1]), int(parts[2])
            self.mission_pub.publish(String(data=json.dumps({'mission': mission, 'target': target})))
            self.get_logger().info(f'GO_TRIGGER: mission 0x{mission:02X}')
            if self.role == 'writer' and mission == 0x00:
                self.start_run()
        elif parts[0] == 'Q' and len(parts) == 3:
            self.heard(parts[2], int(parts[1]))
        elif parts[0] == 'F' and len(parts) == 4:
            rssi, mac = int(parts[1]), parts[2]
            self.heard(mac, rssi)
            try:
                frame = bytes.fromhex(parts[3])
            except ValueError:
                return
            beacon = decode_event_beacon(frame)
            if beacon:
                key = (beacon['origin'], beacon['msg_id'])
                old = self.beacons.get(key)
                # A beacon rebroadcasts its own frame with the stored TTL; relayed copies (and the
                # PEB-Inside brief, TTL 1) arrive with a lower one: the highest TTL names the beacon.
                if old and old['ttl'] > frame[4]:
                    beacon['mac'], beacon['ttl'] = old['mac'], old['ttl']
                else:
                    beacon['mac'], beacon['ttl'] = mac, frame[4]
                self.beacons[key] = beacon
                self.trail_dirty = True
        elif parts[0] == '#' and self.role == 'writer':
            self.on_status(parts[1:])

    def publish_trail(self):
        if not self.trail_dirty:
            return
        self.trail_dirty = False
        out = []
        for origin in sorted({k[0] for k in self.beacons}):
            chain = sorted((b for k, b in self.beacons.items() if k[0] == origin), key=lambda b: b['seq'])
            x = y = h = 0.0
            for b in chain:
                x, y, h = apply_primitives(x, y, h, b['prims'])
                rssi = self.rssi.get(b['mac'], (None, 0))
                out.append({'origin': origin, 'msg_id': b['msg_id'], 'seq': b['seq'], 'type': b['type'],
                            'event': EVENT_NAMES.get(b['type'], '?'), 'value': b['value'],
                            'x': round(x, 2), 'y': round(y, 2), 'mac': b['mac'], 'rssi': rssi[0]})
        self.trail_pub.publish(String(data=json.dumps({'beacons': out})))

    # ---------- Writer: when and how to drop ----------

    def start_run(self):
        self.seq, self.anchor, self.heading, self.last_mac = 0, (0.0, 0.0), 0.0, None
        self.waypoints = []
        self.mission_start = time.time()
        self.save_state()

    def on_reloaded(self, _):
        self.next_index = 0
        self.send('N 0')
        self.save_state()
        self.get_logger().info('Magazine reloaded')

    def udp_loop(self, port):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(('0.0.0.0', port))
        self.get_logger().info(f'Listening for camera events on UDP {port}')
        while rclpy.ok():
            data, _ = sock.recvfrom(256)
            text = data.decode(errors='ignore').strip()
            if text.startswith('hold'):
                try:
                    seconds = float(text.split()[1])
                except (IndexError, ValueError):
                    continue
                self.get_logger().info(f'Camera asks to hold {seconds:.0f} s')
                self.hold_pub.publish(Float32(data=seconds))
            elif text:
                self.on_event(String(data=text))

    def on_event(self, msg):
        parts = msg.data.replace(',', ' ').split()
        try:
            etype = int(parts[0])
            value = int(parts[1]) if len(parts) > 1 else 0
        except (IndexError, ValueError):
            self.get_logger().warn(f'writer_event: expected "<event_type> [value]", got "{msg.data}"')
            return
        pos = self.robot_xy() or (0.0, 0.0)
        now = time.time()
        for t, x, y, when in self.events_seen:
            if t == etype and (now - when < self.event_cooldown or
                               math.hypot(pos[0] - x, pos[1] - y) < self.event_min_distance):
                return  # already marked
        self.events_seen.append((etype, pos[0], pos[1], now))
        self.get_logger().info(f'Event {EVENT_NAMES.get(etype, etype)}: dropping a beacon')
        self.pending = (etype, max(0, min(255, value)))

    def robot_xy(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception:  # noqa: BLE001 - no map yet
            return None
        return tf.transform.translation.x, tf.transform.translation.y

    def link_weak(self, now):
        if self.last_mac:
            seen = self.rssi.get(self.last_mac)
        else:  # before the first beacon: the strongest relay heard recently (PEB-Inside...)
            recent = [v for v in self.rssi.values() if now - v[1] < 3.0]
            seen = max(recent) if recent else None
        if seen is None or now - seen[1] > self.silence_s:
            return True
        return seen[0] < self.rssi_threshold

    def writer_step(self):
        now = time.time()
        pos = self.robot_xy()
        if pos is None:
            return
        last = self.waypoints[-1] if self.waypoints else self.anchor
        if math.hypot(pos[0] - last[0], pos[1] - last[1]) >= 0.10:
            self.waypoints.append(pos)

        if self.loading:
            if now - self.loading['started'] > self.load_timeout:
                self.get_logger().error(f'Beacon {self.loading["mac"]} did not answer: dropped unloaded')
                self.finish_drop(loaded=False)
            return

        left = len(self.magazine) - self.next_index
        if left <= 0:
            if self.pending:
                self.get_logger().error('Magazine empty: event not marked, return to the PEB to reload')
                self.pending = None
            return
        travelled = math.hypot(pos[0] - self.anchor[0], pos[1] - self.anchor[1])
        if self.pending:
            self.drop(*self.pending, pos)
            self.pending = None
        elif left > self.reserve and self.max_spacing > 0 and travelled >= self.max_spacing:
            self.drop(0, 0, pos)  # small test area: fixed spacing
        elif left > self.reserve and travelled >= self.min_spacing and self.link_weak(now):
            if self.weak_since is None:
                self.weak_since = now
            elif now - self.weak_since > 2.0:
                self.drop(0, 0, pos)
        else:
            self.weak_since = None

    def drop(self, etype, value, pos):
        points = simplify([self.anchor] + self.waypoints + [pos], 0.10)[1:]
        prims, end, heading = to_primitives(self.anchor, self.heading, points)
        if len(prims) > 114:  # a LOAD has room for 114 primitives
            prims = prims[:114]
        mac = self.magazine[self.next_index]
        seq = self.seq + 1
        t_s = int(time.time() - self.mission_start)
        hexprims = ''.join(f'{t:02X}{m & 0xFF:02X}' for t, m in prims)
        self.send(f'L {mac} {seq} {t_s} {etype} {value} {hexprims}'.rstrip())
        self.loading = {'mac': mac, 'started': time.time(), 'seq': seq, 'end': end, 'heading': heading}
        self.get_logger().info(f'Beacon #{seq} ({EVENT_NAMES.get(etype, etype)}) at ({pos[0]:.2f}, {pos[1]:.2f}) m, '
                               f'{len(prims)} primitives')
        if not self.require_ack:
            self.finish_drop(loaded=True)

    def on_status(self, words):
        if not self.loading or len(words) < 3 or words[0] != 'load':
            return
        if words[1] == 'ok' and words[2].upper() == self.loading['mac']:
            self.finish_drop(loaded=True)
        elif words[1] in ('refused', 'failed'):
            self.get_logger().error('ESP32: ' + ' '.join(words))
            self.finish_drop(loaded=False)

    def finish_drop(self, loaded):
        self.send('B')  # the rack pushes this beacon out either way: the magazine order is fixed
        self.next_index += 1
        if loaded:
            self.seq = self.loading['seq']
            self.anchor, self.heading = self.loading['end'], self.loading['heading']
            self.last_mac = self.loading['mac']
            self.waypoints = []
            self.weak_since = None
        self.loading = None
        self.save_state()


def main():
    rclpy.init()
    node = BeaconLink()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
