#!/usr/bin/env python3
"""Drive commands from the phone remote (RaspberryPi/web_remote) into ROS.

Runs inside the container (host networking). Listens on UDP 127.0.0.1:5006 for text commands:
  V <vx m/s> <wz rad/s>   drive (resent by the phone page every 150 ms while a button is held)
  S                       stop
  B                       deposit a beacon (forwarded to the ESP32 on /esp32_tx)
/cmd_vel is published at 10 Hz. If no V arrives for 0.6 s (finger lifted, phone asleep, Wi-Fi lost)
the robot stops.
"""
import socket
import time

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String

PORT = 5006
TIMEOUT = 0.6
MAX_V, MAX_W = 0.3, 1.2


def main():
    rclpy.init()
    node = rclpy.create_node('udp_teleop')
    pub = node.create_publisher(Twist, 'cmd_vel', 10)
    esp32_tx = node.create_publisher(String, 'esp32_tx', 10)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(('127.0.0.1', PORT))
    sock.settimeout(0.1)
    vx = wz = 0.0
    last = 0.0
    next_pub = 0.0
    print(f'udp_teleop listening on 127.0.0.1:{PORT}', flush=True)
    try:
        while rclpy.ok():
            try:
                data = sock.recv(256).decode(errors='ignore').split()
            except socket.timeout:
                data = []
            if data:
                if data[0] == 'V' and len(data) == 3:
                    try:
                        vx = max(-MAX_V, min(MAX_V, float(data[1])))
                        wz = max(-MAX_W, min(MAX_W, float(data[2])))
                        last = time.time()
                    except ValueError:
                        pass
                elif data[0] == 'S':
                    vx = wz = 0.0
                elif data[0] == 'B':
                    esp32_tx.publish(String(data='B'))
                    print('beacon deposit sent', flush=True)
            if time.time() - last > TIMEOUT:
                vx = wz = 0.0
            now = time.time()
            if now >= next_pub or data:
                msg = Twist()
                msg.linear.x, msg.angular.z = vx, wz
                pub.publish(msg)
                next_pub = now + 0.1
    finally:
        pub.publish(Twist())
        time.sleep(0.1)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
