#!/usr/bin/env python3
"""Save the latest /scan as a top-down PNG: robot in the centre (red), forward = up, 1 m grid.

Usage inside the container: python3 /ws/scripts/save_scan.py [/ws/maps/scan.png] [range_m]
Works with the robot standing still, unlike the SLAM map which only grows when the robot moves.
"""
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from save_map import write_png  # noqa: E402

SIZE = 600  # pixels


class ScanGrabber(Node):

    def __init__(self):
        super().__init__('scan_png')
        self.scan = None
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        self.scan = msg


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else '/ws/maps/scan.png'
    view = float(sys.argv[2]) if len(sys.argv) > 2 else 4.0  # metres from the robot to the image edge
    os.makedirs(os.path.dirname(path), exist_ok=True)
    rclpy.init()
    node = ScanGrabber()
    end = time.time() + 5.0
    while node.scan is None and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.scan is None:
        sys.exit('No /scan received in 5 s. Is the LiDAR running?')
    scan = node.scan

    img = [[[255, 255, 255] for _ in range(SIZE)] for _ in range(SIZE)]
    centre = SIZE // 2
    px_per_m = centre / view

    def plot(x, y, colour, radius=1):
        # robot frame: x forward -> image up, y left -> image left
        col = int(centre - y * px_per_m)
        row = int(centre - x * px_per_m)
        for dr in range(-radius, radius + 1):
            for dc in range(-radius, radius + 1):
                if 0 <= row + dr < SIZE and 0 <= col + dc < SIZE:
                    img[row + dr][col + dc] = list(colour)

    for metre in range(1, int(view) + 1):  # range rings every metre
        for k in range(720):
            a = k * math.pi / 360
            plot(metre * math.cos(a), metre * math.sin(a), (210, 210, 210), 0)

    valid = 0
    for i, r in enumerate(scan.ranges):
        if scan.range_min < r < scan.range_max and math.isfinite(r):
            a = scan.angle_min + i * scan.angle_increment
            plot(r * math.cos(a), r * math.sin(a), (0, 0, 0), 1)
            valid += 1
    plot(0.0, 0.0, (220, 0, 0), 5)
    plot(0.3, 0.0, (220, 0, 0), 2)  # nose: shows which way is forward

    write_png(path, SIZE, SIZE, [bytes(c for px in row for c in px) for row in img])
    print(f'saved {path}: {valid} of {len(scan.ranges)} points valid, grey rings every 1 m, forward = up')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
