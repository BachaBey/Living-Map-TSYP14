#!/usr/bin/env python3
"""Subscribe to /scan for a few seconds and print rate, points per scan and valid ranges."""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanCheck(Node):

    def __init__(self):
        super().__init__('scan_check')
        self.stamps, self.arrivals, self.last = [], [], None
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        self.stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        self.arrivals.append(time.time())
        self.last = msg


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
    rclpy.init()
    node = ScanCheck()
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    n = len(node.arrivals)
    print(f'{n} scans in {seconds:.0f} s -> {n / seconds:.2f} Hz received')
    if n > 1:
        stamp_rate = (n - 1) / (node.stamps[-1] - node.stamps[0])
        print(f'rate from scan timestamps: {stamp_rate:.2f} Hz')
    if node.last:
        r = node.last.ranges
        valid = [x for x in r if node.last.range_min < x < node.last.range_max]
        print(f'last scan: {len(r)} points, {len(valid)} valid, '
              f'closest {min(valid):.2f} m, farthest {max(valid):.2f} m' if valid else f'last scan: {len(r)} points, none valid')
        # distance straight ahead / left / behind / right, for a sanity check against the room
        for name, angle in (('front', 0.0), ('left', 1.5708), ('back', 3.1416), ('right', -1.5708)):
            i = round((angle - node.last.angle_min) / node.last.angle_increment) % len(r)
            print(f'  {name:5s} {r[i]:.2f} m')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
