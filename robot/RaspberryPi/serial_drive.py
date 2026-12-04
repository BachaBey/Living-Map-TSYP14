#!/usr/bin/env python3
"""Drive the robot from the Raspberry Pi over the USB cable to the ESP32 (no ROS needed).

The ESP32 must run Firmware/base_controller. Usage:
    python3 serial_drive.py            keyboard driving
    python3 serial_drive.py --test     automatic forward / backward / left / right test
    python3 serial_drive.py --imu      live gyro, integrated heading and accelerometer
    python3 serial_drive.py --port /dev/ttyUSB1 --speed 300

Keyboard (AZERTY): z forward, s backward, q left, d right, space stop, + / - speed,
b drop a beacon (the ESP32 counts them, the count is shown), r zero encoders and heading,
c recalibrate the gyro (robot still), x quit.
A move keeps going until another key is pressed; the script resends it 20 times per second
because the ESP32 stops the motors if it hears nothing for 500 ms.
"""

import argparse
import glob
import math
import os
import select
import sys
import termios
import time
import tty

import serial

SEND_PERIOD = 0.05  # s, 20 Hz


def heading_deg(yaw):
    """Heading for display, compass style: degrees, wrapped to -180..+180, + = turned right.

    yaw itself stays counter-clockwise positive (+ = left), the convention ROS and the beacon TURN
    primitives use; only what is printed is flipped.
    """
    return -math.degrees(math.atan2(math.sin(yaw), math.cos(yaw)))


def find_port():
    # /dev/esp32 comes from RaspberryPi/udev/99-living-map.rules; the LiDAR is also a ttyUSB device
    if os.path.exists('/dev/esp32'):
        return '/dev/esp32'
    ports = sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*'))
    if not ports:
        sys.exit('No ESP32 found on /dev/esp32 or /dev/ttyUSB*. Is the USB cable plugged in?')
    return ports[0]


class Esp32:

    def __init__(self, port):
        self.serial = serial.Serial(port, 115200, timeout=0)
        self.buffer = b''
        self.last = None  # last E line: (t_ms, enc_left, enc_right, vel_left, vel_right)
        self.imu = None   # last I line: (t_ms, gx, gy, gz, ax, ay, az), mrad/s and mm/s^2
        self.yaw = 0.0    # heading integrated from gz, rad, counter-clockwise positive
        self.beacons = None   # beacons deposited so far (kept by the ESP32 in its flash)
        self.rack = 'ready'   # beacon rack: ready / dropping / returning
        self.queued = 0       # deposits waiting for the rack
        # After the Pi boots the ESP32 can stay silent until reset: pulse EN through RTS every time.
        # It then boots and calibrates the gyro for 2 s, so the robot must be still meanwhile.
        self.serial.dtr = False
        self.serial.rts = True
        time.sleep(0.1)
        self.serial.rts = False
        print('Resetting the ESP32, keep the robot still for 3 s...')
        time.sleep(3.0)
        self.serial.reset_input_buffer()

    def send(self, left_mm_s, right_mm_s):
        self.serial.write(f'V {left_mm_s} {right_mm_s}\n'.encode())

    def stop(self):
        self.serial.write(b'S\n')

    def poll(self):
        self.buffer += self.serial.read(self.serial.in_waiting or 1)
        while b'\n' in self.buffer:
            raw, self.buffer = self.buffer.split(b'\n', 1)
            parts = raw.decode(errors='ignore').split()
            if parts and parts[0] == '#':
                self.on_status(parts)
                continue
            try:
                if len(parts) == 6 and parts[0] == 'E':
                    self.last = tuple(int(p) for p in parts[1:])
                elif len(parts) == 8 and parts[0] == 'I':
                    imu = tuple(int(p) for p in parts[1:])
                    if self.imu:
                        self.yaw += imu[3] / 1000.0 * (imu[0] - self.imu[0]) / 1000.0
                    self.imu = imu
            except ValueError:
                pass

    def on_status(self, parts):
        """Beacon messages from the ESP32 (see Firmware/base_controller)."""
        text = ' '.join(parts[1:])
        try:
            if text.startswith('beacons deposited so far'):
                self.beacons = int(parts[-1])
            elif text.startswith('deposit start'):
                self.rack = 'dropping'
                self.queued = max(self.queued - 1, 0)  # a queued deposit has just started
            elif text.startswith('beacon deposited'):
                self.beacons = int(parts[-1])
                self.rack = 'returning' if self.beacons % 2 == 0 else 'ready'
                print(f'\n*** beacon {self.beacons} dropped ***')
            elif text.startswith('rack back'):
                self.rack = 'ready'
            elif text.startswith('deposit queued'):
                self.queued = int(parts[3].strip('('))
        except (ValueError, IndexError):
            pass

    def drop_beacon(self):
        self.serial.write(b'B\n')

    def run_for(self, left, right, seconds):
        end = time.time() + seconds
        while time.time() < end:
            self.send(left, right)
            self.poll()
            time.sleep(SEND_PERIOD)


def wait_for_data(esp):
    end = time.time() + 3.0
    while esp.last is None and time.time() < end:
        esp.poll()
        time.sleep(0.05)
    if esp.last is None:
        sys.exit('Connected, but no data from the ESP32. Is base_controller flashed on it?')


def run_test(esp, speed):
    print('Robot on a stand! Starting in 3 s...')
    time.sleep(3)
    moves = [('FORWARD', speed, speed, '+', '+'),
             ('BACKWARD', -speed, -speed, '-', '-'),
             ('LEFT', -speed, speed, '-', '+'),
             ('RIGHT', speed, -speed, '+', '-')]
    for name, left, right, exp_l, exp_r in moves:
        esp.poll()
        start = esp.last
        esp.run_for(left, right, 1.0)
        esp.stop()
        esp.run_for(0, 0, 0.5)
        d_left = esp.last[1] - start[1]
        d_right = esp.last[2] - start[2]
        ok = ((d_left > 0) == (exp_l == '+')) and ((d_right > 0) == (exp_r == '+'))
        print(f'{name:9s} encoders L={d_left:+6d}  R={d_right:+6d}   '
              f'expected L{exp_l} R{exp_r}   {"OK" if ok else "CHECK"}')


def run_imu(esp):
    print('Turn the robot by hand: a quarter turn to the right should read about +90 deg. Ctrl+C to quit.')
    esp.yaw = 0.0
    try:
        while True:
            esp.poll()
            if esp.imu:
                _, gx, gy, gz, ax, ay, az = esp.imu
                print(f'\rgyro z {gz / 1000:+6.2f} rad/s | heading {heading_deg(esp.yaw):+7.1f} deg | '
                      f'gyro x {gx / 1000:+5.2f} y {gy / 1000:+5.2f} | '
                      f'accel {ax / 1000:+5.2f} {ay / 1000:+5.2f} {az / 1000:+5.2f} m/s2   ',
                      end='', flush=True)
            time.sleep(SEND_PERIOD)
    except KeyboardInterrupt:
        print()


def run_keyboard(esp, speed):
    moves = {'z': (1, 1), 's': (-1, -1), 'q': (-1, 1), 'd': (1, -1), ' ': (0, 0)}
    direction = (0, 0)
    old_settings = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    print('z/q/s/d move, space stop, +/- speed, b drop a beacon, r zero, c recalibrate gyro (keep still), x quit')
    esp.serial.write(b'N\n')  # ask the ESP32 how many beacons are already out
    try:
        while True:
            if select.select([sys.stdin], [], [], 0)[0]:
                key = sys.stdin.read(1).lower()  # b and B both drop a beacon
                if key == 'x':
                    break
                if key in moves:
                    direction = moves[key]
                elif key == '+':
                    speed = min(speed + 50, 500)
                elif key == '-':
                    speed = max(speed - 50, 50)
                elif key == 'r':
                    esp.serial.write(b'R\n')
                    esp.yaw = 0.0
                elif key == 'b':
                    esp.drop_beacon()  # the stepper pushes the rack; a press while it moves is queued
                    print('\nbeacon drop requested')
                elif key == 'c':
                    direction = (0, 0)
                    esp.serial.write(b'G\n')  # the ESP32 stops the motors and measures the bias for 2 s
                    esp.yaw = 0.0
            esp.send(direction[0] * speed, direction[1] * speed)
            esp.poll()
            if esp.last:
                _, enc_l, enc_r, vel_l, vel_r = esp.last
                heading = f' | heading {heading_deg(esp.yaw):+6.1f} deg' if esp.imu else ''
                count = '?' if esp.beacons is None else esp.beacons
                queued = f' +{esp.queued} queued' if esp.queued else ''
                print(f'\rtarget {direction[0] * speed:+4d} {direction[1] * speed:+4d} mm/s | '
                      f'speed L={vel_l:+4d} R={vel_r:+4d} | enc L={enc_l:+7d} R={enc_r:+7d}{heading} | '
                      f'BEACONS {count} ({esp.rack}{queued})   ',
                      end='', flush=True)
            time.sleep(SEND_PERIOD)
    finally:
        esp.stop()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        print()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', help='serial port, default: /dev/esp32')
    parser.add_argument('--speed', type=int, default=250, help='track speed in mm/s (default 250)')
    parser.add_argument('--test', action='store_true', help='run the automatic direction test')
    parser.add_argument('--imu', action='store_true', help='show live IMU readings (motors stay off)')
    args = parser.parse_args()

    port = args.port or find_port()
    print(f'Opening {port}...')
    esp = Esp32(port)
    wait_for_data(esp)
    print('ESP32 is talking.')
    if args.test:
        run_test(esp, args.speed)
    elif args.imu:
        run_imu(esp)
    else:
        run_keyboard(esp, args.speed)


if __name__ == '__main__':
    main()
