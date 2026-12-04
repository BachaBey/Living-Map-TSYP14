#!/usr/bin/env python3
"""Drive a short sequence of straight moves through /cmd_vel (base_bridge must be running).

Usage inside the container: python3 /ws/scripts/drive_moves.py [speed_m_s] [seconds] [repeats] [fwd]
Each repeat drives forward then backward for the given time, with a pause in between, so the
robot ends near its start; with "fwd" it only drives forward (backward moves of the heavy robot
sometimes stall one track, which pivots it and confuses SLAM without the IMU). Prints the distance each move covered according to /odom. Used to give
SLAM some motion without turning.
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def main():
    speed = float(sys.argv[1]) if len(sys.argv) > 1 else 0.2
    seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 2.0
    repeats = int(sys.argv[3]) if len(sys.argv) > 3 else 2
    forward_only = len(sys.argv) > 4 and sys.argv[4] == 'fwd'
    rclpy.init()
    node = rclpy.create_node('drive_moves')
    pub = node.create_publisher(Twist, 'cmd_vel', 10)
    pose = {}
    node.create_subscription(Odometry, 'odom', lambda m: pose.update(x=m.pose.pose.position.x,
                                                                     y=m.pose.pose.position.y), 10)

    def spin_for(duration, v=None):
        msg = Twist()
        msg.linear.x = v or 0.0
        end = time.time() + duration
        while time.time() < end:
            if v is not None:
                pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)

    spin_for(3.0)  # let the publisher connect and the first odometry arrive
    if not pose:
        print('No /odom: is base_bridge running (robot.launch.py)?')
    try:
        for i in range(repeats):
            moves = (('forward ', speed),) if forward_only else (('forward ', speed), ('backward', -speed))
            for label, v in moves:
                start = dict(pose)
                spin_for(seconds, v)
                spin_for(1.5, 0.0)  # stop and let SLAM catch up
                moved = math.hypot(pose.get('x', 0) - start.get('x', 0), pose.get('y', 0) - start.get('y', 0))
                print(f'{i + 1}/{repeats} {label}: moved {moved * 100:.0f} cm by the encoders', flush=True)
    finally:
        spin_for(0.5, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
