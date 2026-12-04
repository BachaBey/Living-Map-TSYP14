"""Cut the live SLAM map into MAP_TILE frames for the beacon network (CommandPost/MQTT_PROTOCOL.md).

The map is resampled into tiles of 16 x 16 cells of 5 cm in the local frame (origin at PEB-Inside,
where the Writer starts mapping). Each cell takes 2 bits: 0 unknown, 1 free, 2 wall. Tiles that
changed are sent first, nearest to the Writer first, within a radio budget; unchanged tiles are
resent slowly so a tile lost on the way is eventually replaced. The Writer pose is sent too.

Output: text lines on /esp32_tx, written to the Writer ESP32 by base_bridge:
  T <tx> <ty> <ver> <128 hex chars>     one tile (64 bytes of cells)
  P <x_cm> <y_cm> <yaw_cdeg> <t_s>      Writer pose
The ESP32 packs them into ESP-NOW frames and broadcasts them to the beacons.
"""

import math

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

TILE = 16          # cells per tile side
CELL = 0.05        # m, tile cell size (protocol)
FREE_MAX = 25      # occupancy below this is free
OCCUPIED_MIN = 65  # occupancy from this up is a wall; in between stays unknown


class MapTiler(Node):

    def __init__(self):
        super().__init__('map_tiler')
        self.tiles_per_s = self.declare_parameter('tiles_per_second', 5.0).value
        self.refresh_per_s = self.declare_parameter('refresh_tiles_per_second', 0.5).value
        self.pose_period = self.declare_parameter('pose_period', 0.5).value

        self.map = None
        self.dirty = {}      # (tx, ty) -> bytes that differ from what was last sent
        self.sent = {}       # (tx, ty) -> bytes last sent
        self.versions = {}   # (tx, ty) -> uint8 version
        self.sent_at = {}    # (tx, ty) -> time last sent, for the slow refresh
        self.start = self.get_clock().now()

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, qos)
        self.out = self.create_publisher(String, 'esp32_tx', 50)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_timer(1.0 / self.tiles_per_s, self.send_changed_tile)
        if self.refresh_per_s > 0:
            self.create_timer(1.0 / self.refresh_per_s, self.refresh_tile)
        self.create_timer(self.pose_period, self.send_pose)

    def on_map(self, msg):
        # slam_toolbox publishes a new map every couple of seconds: encode it once, keep the changes
        self.map = msg
        txs, tys = self.tile_range()
        for tx in txs:
            for ty in tys:
                cells = self.encode(tx, ty)
                if cells is not None and cells != self.sent.get((tx, ty)):
                    self.dirty[(tx, ty)] = cells

    def robot(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except TransformException:
            return None
        q = tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return tf.transform.translation.x, tf.transform.translation.y, yaw

    def seconds(self):
        return int((self.get_clock().now() - self.start).nanoseconds / 1e9)

    # ---------- map -> tiles ----------

    def tile_range(self):
        """Tile indices covering the SLAM map."""
        info = self.map.info
        x0, y0 = info.origin.position.x, info.origin.position.y
        x1, y1 = x0 + info.width * info.resolution, y0 + info.height * info.resolution
        size = TILE * CELL
        return (range(math.floor(x0 / size), math.ceil(x1 / size)),
                range(math.floor(y0 / size), math.ceil(y1 / size)))

    def encode(self, tx, ty):
        """64 bytes for tile (tx, ty), resampled from the SLAM grid; None if fully unknown."""
        info = self.map.info
        res, w, h = info.resolution, info.width, info.height
        ox, oy = info.origin.position.x, info.origin.position.y
        data = self.map.data
        out = bytearray(TILE * TILE // 4)
        known = False
        for j in range(TILE):
            y = (ty * TILE + j + 0.5) * CELL
            gy = int((y - oy) / res)
            if not 0 <= gy < h:
                continue
            row = gy * w
            for i in range(TILE):
                x = (tx * TILE + i + 0.5) * CELL
                gx = int((x - ox) / res)
                if not 0 <= gx < w:
                    continue
                v = data[row + gx]
                if v < 0:
                    continue
                cell = 1 if v < FREE_MAX else 2 if v >= OCCUPIED_MIN else 0
                if cell:
                    n = j * TILE + i
                    out[n >> 2] |= cell << ((n & 3) * 2)
                    known = True
        return bytes(out) if known else None

    def send_tile(self, key, cells):
        version = (self.versions.get(key, -1) + 1) & 255
        self.versions[key] = version
        self.sent[key] = cells
        self.sent_at[key] = self.get_clock().now()
        self.out.publish(String(data=f'T {key[0]} {key[1]} {version} {cells.hex()}'))

    def send_changed_tile(self):
        """Send the changed tile nearest to the Writer (one per call, i.e. tiles_per_second)."""
        if not self.dirty:
            return
        robot = self.robot() or (0.0, 0.0, 0.0)
        size = TILE * CELL
        key = min(self.dirty, key=lambda k: math.hypot((k[0] + 0.5) * size - robot[0],
                                                       (k[1] + 0.5) * size - robot[1]))
        self.send_tile(key, self.dirty.pop(key))

    def refresh_tile(self):
        """Resend the tile that was sent longest ago, in case the radio lost it."""
        if not self.sent_at:
            return
        key = min(self.sent_at, key=lambda k: self.sent_at[k].nanoseconds)
        self.send_tile(key, self.sent[key])

    def send_pose(self):
        robot = self.robot()
        if robot is None:
            return
        x, y, yaw = robot
        self.out.publish(String(data=f'P {round(x * 100)} {round(y * 100)} '
                                     f'{round(math.degrees(yaw) * 100)} {self.seconds()}'))


def main():
    rclpy.init()
    node = MapTiler()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
