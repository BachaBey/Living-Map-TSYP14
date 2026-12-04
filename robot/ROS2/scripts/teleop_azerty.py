#!/usr/bin/env python3
"""Keyboard driving through ROS (/cmd_vel), AZERTY keys, while the robot stack runs.

Usage inside the container: python3 /ws/scripts/teleop_azerty.py
  z forward   s backward   q turn left   d turn right   space stop
  + / -  faster / slower   b deposit a beacon   x quit
A move keeps going until another key is pressed; the command is resent 10 times per second because
base_bridge stops the robot when /cmd_vel goes quiet for 0.5 s.
"""
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String

MOVES = {'z': (1, 0), 's': (-1, 0), 'q': (0, 1), 'd': (0, -1), ' ': (0, 0)}
NAMES = {(1, 0): 'forward', (-1, 0): 'backward', (0, 1): 'turn left', (0, -1): 'turn right', (0, 0): 'stopped'}
TURN_RATE = 0.8  # rad/s for q / d


def main():
    rclpy.init()
    node = rclpy.create_node('teleop_azerty')
    pub = node.create_publisher(Twist, 'cmd_vel', 10)
    esp32_tx = node.create_publisher(String, 'esp32_tx', 10)  # base_bridge forwards it to the ESP32
    speed = 0.15
    move = (0, 0)
    old = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    print('z forward | s backward | q left | d right | space stop | +/- speed | b beacon | x quit')
    try:
        while True:
            if select.select([sys.stdin], [], [], 0.1)[0]:
                key = sys.stdin.read(1).lower()
                if key == 'x':
                    break
                if key in MOVES:
                    move = MOVES[key]
                elif key == '+':
                    speed = min(speed + 0.05, 0.3)
                elif key == '-':
                    speed = max(speed - 0.05, 0.05)
                elif key == 'b':
                    esp32_tx.publish(String(data='B'))
                    print('\nbeacon deposit sent')
            msg = Twist()
            msg.linear.x = move[0] * speed
            msg.angular.z = move[1] * TURN_RATE
            pub.publish(msg)
            print(f'\r{NAMES[move]:10s}  speed {speed:.2f} m/s   ', end='', flush=True)
    finally:
        pub.publish(Twist())  # stop the robot
        time.sleep(0.2)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        print('\nstopped')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
