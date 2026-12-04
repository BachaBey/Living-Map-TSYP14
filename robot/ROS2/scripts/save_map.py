#!/usr/bin/env python3
"""Save the current /map from slam_toolbox as a PNG (white free, black walls, grey unknown).

Usage inside the container: python3 /ws/scripts/save_map.py [/ws/maps/map.png] [scale]
scale enlarges each 5 cm cell to scale x scale pixels for viewing (default 4).
The robot's position is drawn as a red dot when the map -> base_link transform is available.
"""
import os
import struct
import sys
import time
import zlib

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener


def write_png(path, width, height, rows):
    """rows: list of bytes objects, RGB, top row first."""
    raw = b''.join(b'\x00' + row for row in rows)

    def chunk(kind, data):
        return struct.pack('>I', len(data)) + kind + data + struct.pack('>I', zlib.crc32(kind + data))

    with open(path, 'wb') as f:
        f.write(b'\x89PNG\r\n\x1a\n')
        f.write(chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0)))
        f.write(chunk(b'IDAT', zlib.compress(raw, 9)))
        f.write(chunk(b'IEND', b''))


class MapSaver(Node):

    def __init__(self):
        super().__init__('map_saver_png')
        self.map = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, qos)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def on_map(self, msg):
        self.map = msg


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else '/ws/maps/map.png'
    scale = int(sys.argv[2]) if len(sys.argv) > 2 else 4
    os.makedirs(os.path.dirname(path), exist_ok=True)
    rclpy.init()
    node = MapSaver()
    end = time.time() + 10.0
    while node.map is None and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    if node.map is None:
        sys.exit('No /map received in 10 s. Is slam_toolbox running and has the robot moved?')
    for _ in range(10):  # give the TF listener a moment to fill its buffer
        rclpy.spin_once(node, timeout_sec=0.1)

    m = node.map
    w, h, res = m.info.width, m.info.height, m.info.resolution
    ox, oy = m.info.origin.position.x, m.info.origin.position.y
    colours = {-1: (160, 160, 160)}
    pixels = [[colours[-1] if v < 0 else ((255, 255, 255) if v < 25 else (0, 0, 0)) for v in m.data[y * w:(y + 1) * w]]
              for y in range(h)]

    try:
        tf = node.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        rx = int((tf.transform.translation.x - ox) / res)
        ry = int((tf.transform.translation.y - oy) / res)
        for dy in range(-2, 3):
            for dx in range(-2, 3):
                if 0 <= rx + dx < w and 0 <= ry + dy < h:
                    pixels[ry + dy][rx + dx] = (220, 0, 0)
    except Exception:  # no transform yet: save the map without the robot
        pass

    # Occupancy grid row 0 is the bottom of the map; PNG row 0 is the top
    rows = []
    for row in reversed(pixels):
        line = bytes(c for px in row for c in px * scale)
        rows.extend([line] * scale)
    write_png(path, w * scale, h * scale, rows)
    known = sum(1 for v in m.data if v >= 0)
    print(f'saved {path}: {w}x{h} cells at {res:.2f} m ({w * res:.1f} x {h * res:.1f} m), '
          f'{known * res * res:.1f} m2 explored')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
