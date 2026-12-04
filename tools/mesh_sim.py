#!/usr/bin/env python3
"""Simulate the ESP8266 testbed and write a bridge log for roidome-tui.

No hardware needed: this plays the validation checklist of
experiments/esp8266-mesh-test (v1 frames, 32-entry dedup that never forgets)
with beacons A and B from docs/hardware/boards.md plus a simulated beacon C,
and writes what the bridge would print.

  tools/mesh_sim.py > sim.log
  cd tools/roidome_tui && cargo run --release -- --replay ../../sim.log --realtime

Timeline (seconds after the bridge boots):
   0  bridge READY; beacons rebroadcast their stored frame every ~3 s
   8  inject EVENT 0x2001 ttl=3  -> every beacon relays it once with ttl=2
  16  inject EVENT 0x2002 ttl=2  -> relayed with ttl=1
  23  inject EVENT 0x2003 ttl=1  -> ttl 1->0, nobody relays it
  29  inject EVENT 0x2005 with a bad checksum -> beacons drop it
  33  a corrupted packet reaches the bridge (shows as BAD)
  37  inject GO_TRIGGER 0x3001, 42 inject STATUS 0x4001 -> relayed unmodified
  48  beacon C runs out of battery and goes silent (row turns stale)
"""
import argparse
import random
import struct

BRIDGE = "24:d7:eb:ee:f5:bd"
BOOT_MS = 1_843  # bridge uptime when it prints READY


def xor(data: bytes) -> int:
    x = 0
    for b in data:
        x ^= b
    return x


def seal(body: bytes, bad: bool = False) -> bytes:
    return body + bytes([xor(body) ^ (0xFF if bad else 0)])


def event(msg_id, seq, ttl, ev, val, prims=(), ts=0, bad=False):
    p = b"".join(bytes([0, m]) if k == "F" else bytes([1, m & 0xFF]) for k, m in prims)
    return seal(struct.pack(">BHBBIBBB", 0x01, msg_id, seq, ttl, ts, ev, val, len(prims)) + p, bad)


def go(msg_id, mission):
    return seal(struct.pack(">BHB", 0x02, msg_id, mission))


def status(msg_id, payload: bytes):
    return seal(struct.pack(">BH", 0x04, msg_id) + payload)


def with_ttl(frame: bytes, ttl: int) -> bytes:
    """What a beacon relays: EVENT_BEACON gets ttl-1 and a fresh checksum."""
    if frame[0] != 0x01:
        return frame
    body = bytearray(frame[:-1])
    body[4] = ttl
    return seal(bytes(body))


class Beacon:
    def __init__(self, mac, frame, phase, dies_at=None):
        self.mac, self.frame, self.next_tx, self.dies_at = mac, frame, phase, dies_at
        self.seen = {struct.unpack(">H", frame[1:3])[0]}

    def alive(self, t):
        return self.dies_at is None or t < self.dies_at


def simulate(duration: float, seed: int):
    rng = random.Random(seed)
    beacons = [
        Beacon("f8:b3:b7:81:7f:43", event(0x0A01, 1, 3, 0x00, 0, [("F", 100), ("T", 90)], ts=12), 0.6),
        Beacon("24:d7:eb:ee:f9:d9", event(0x0B01, 2, 3, 0x01, 180, [("F", 220), ("T", -45), ("F", 60)], ts=41), 1.7),
        Beacon("5c:cf:7f:3a:91:0e", event(0x0C01, 3, 3, 0x02, 230, [("T", 90), ("F", 150), ("F", 80)], ts=77), 2.4,
               dies_at=48.0),
    ]
    injections = [
        (8.0, event(0x2001, 0, 3, 0x03, 0, [("F", 40)])),
        (16.0, event(0x2002, 0, 2, 0x01, 120)),
        (23.0, event(0x2003, 0, 1, 0x02, 90)),
        (29.0, event(0x2005, 0, 3, 0x00, 0, bad=True)),
        (37.0, go(0x3001, 0)),
        (42.0, status(0x4001, bytes([0x02, 87]))),
    ]

    out = []  # (t, line)
    pending = []  # (t, beacon, frame) packets in the air towards beacons

    def heard_by_bridge(t, mac, frame):
        out.append((t, f"RX {BOOT_MS + int(t * 1000)} {mac} {frame.hex()}"))

    def deliver(t, src_mac, frame):
        """A broadcast reaches every other live beacon (all in range on the bench)."""
        if xor(frame[:-1]) != frame[-1]:
            return  # bad checksum: dropped, STAT bad +1
        for b in beacons:
            if b.mac != src_mac and b.alive(t):
                pending.append((t + rng.uniform(0.004, 0.030), b, frame))

    out.append((0.0, f"READY bridge mac={BRIDGE.upper()} channel=1"))

    tick, t = 0.01, 0.0
    inj = list(injections)
    while t < duration:
        for b in beacons:
            if b.alive(t) and t >= b.next_tx:
                if rng.random() > 0.04:  # the odd lost packet
                    heard_by_bridge(t + rng.uniform(0.002, 0.012), b.mac, b.frame)
                deliver(t, b.mac, b.frame)
                b.next_tx = t + 3.0 + rng.uniform(-0.15, 0.15)

        while inj and t >= inj[0][0]:
            _, f = inj.pop(0)
            ms = BOOT_MS + int(t * 1000)
            out.append((t, f"TX {f.hex()}"))
            out.append((t + 0.003, f"OK TX {len(f)} {ms + 3}"))
            deliver(t, BRIDGE, f)

        if abs(t - 33.0) < tick / 2:  # interference: a mangled copy of B's frame
            mangled = bytearray(beacons[1].frame)
            mangled[7] ^= 0x10
            heard_by_bridge(t, beacons[1].mac, bytes(mangled))

        due = [p for p in pending if p[0] <= t]
        pending[:] = [p for p in pending if p[0] > t]
        for at, b, f in due:
            msg_id = struct.unpack(">H", f[1:3])[0]
            if msg_id in b.seen:
                continue  # dedup ring
            b.seen.add(msg_id)
            relay = with_ttl(f, f[4] - 1) if f[0] == 0x01 else f
            if f[0] == 0x01 and relay[4] == 0:
                continue  # DROP(ttl)
            heard_by_bridge(at + rng.uniform(0.002, 0.010), b.mac, relay)
            deliver(at, b.mac, relay)

        t = round(t + tick, 4)

    out.sort(key=lambda x: x[0])
    return [line for _, line in out]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--duration", type=float, default=70.0, help="seconds of mesh traffic")
    ap.add_argument("--seed", type=int, default=7)
    args = ap.parse_args()
    print("\n".join(simulate(args.duration, args.seed)))


if __name__ == "__main__":
    main()
