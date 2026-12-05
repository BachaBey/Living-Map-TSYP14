"""Bridge between ROS 2 and the ESP32 base controller (Firmware/base_controller).

Subscribes to /cmd_vel, converts it to left/right track speeds and sends them to the ESP32 as
"V <left_mm_s> <right_mm_s>". Reads the "E <t_ms> <enc_left> <enc_right> <vl> <vr>" lines the
ESP32 streams at 50 Hz and publishes /odom and the odom -> base_link transform. The
"I <t_ms> <gx> <gy> <gz> <ax> <ay> <az>" lines (GY-521 / MPU-6050, mrad/s and mm/s^2) are
published as /imu for the EKF.

Beacon network: lines on /esp32_tx go to the ESP32 as they are (map tiles, pose, beacon loads), and
the ESP32's radio lines (O orders, F beacon frames, Q signal strength) and "#" status lines are
published on /esp32_rx for beacon_link.
"""

import math
import time

import rclpy
import serial
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32, String
from tf2_ros import TransformBroadcaster


class BaseBridge(Node):

    def __init__(self):
        super().__init__('base_bridge')
        self.port = self.declare_parameter('port', '/dev/esp32').value
        self.baud = self.declare_parameter('baud', 115200).value
        self.track_width = self.declare_parameter('track_width', 0.20).value
        self.counts_per_meter_left = self.declare_parameter('counts_per_meter_left', 890.0).value
        self.counts_per_meter_right = self.declare_parameter('counts_per_meter_right', 831.0).value
        self.max_speed = self.declare_parameter('max_speed', 0.4).value
        self.cmd_timeout = self.declare_parameter('cmd_timeout', 0.5).value
        # Reopen the port if no valid line arrives for this long (cable replugged, ESP32 reset).
        # The ESP32 gyro calibration at boot takes 2 s, so keep this above that.
        self.reconnect_after = self.declare_parameter('reconnect_after', 4.0).value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.imu_frame = self.declare_parameter('imu_frame', 'imu_link').value
        # Turn off once an EKF (robot_localization) publishes odom -> base_link instead
        self.publish_tf = self.declare_parameter('publish_tf', True).value
        # Turn-in-place pulses ("K <pwm> <cycle_ms> <min_on_ms> <full_mm_s>"), sent after every ESP32 reset.
        # Short pulses with stops between them: the LiDAR (about 4-7 scans/s) gets still scans to match,
        # and a 0.8 rad/s request turns at about a third of full speed. Empty = firmware default.
        self.turn_pulses = self.declare_parameter('turn_pulses', 'K 235 1000 300 250').value

        self.target_left = 0.0
        self.target_right = 0.0
        self.last_cmd_time = self.get_clock().now()

        self.x = self.y = self.theta = 0.0
        self.serial = None
        self.open_serial()

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.imu_pub = self.create_publisher(Imu, 'imu', 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)
        # Lines for the ESP32 to broadcast on the beacon network (map tiles, pose: map_tiler)
        self.create_subscription(String, 'esp32_tx', self.on_esp32_tx, 50)
        self.rx_pub = self.create_publisher(String, 'esp32_rx', 50)
        # /hold (seconds): stop the tracks that long whatever /cmd_vel says (camera assessing a victim)
        self.hold_until = 0.0
        self.create_subscription(Float32, 'hold', self.on_hold, 10)
        self.create_timer(0.05, self.send_command)  # 20 Hz, well inside the 500 ms firmware timeout
        self.create_timer(0.01, self.read_serial)
    def open_serial(self):
        # Opening the port resets the ESP32; its first lines are boot noise and are ignored
        if self.serial:
            try:
                self.serial.close()
            except (serial.SerialException, OSError):
                pass
        try:
            self.serial = serial.Serial(self.port, self.baud, timeout=0)
            # After the Pi boots the ESP32 can stay silent until reset: pulse EN through RTS.
            # It boots and calibrates the gyro in about 2.5 s, within reconnect_after.
            self.serial.dtr = False
            self.serial.rts = True
            time.sleep(0.1)
            self.serial.rts = False
            self.get_logger().info(f'Connected to ESP32 on {self.port}, resetting it (keep the robot still)')
        except (serial.SerialException, OSError) as e:
            self.serial = None
            self.get_logger().warn(f'Cannot open {self.port}: {e}')
        self.buffer = b''
        self.last_counts = None  # the ESP32 restarts its encoder counts after a reset
        self.last_rx = self.get_clock().now()

    def on_esp32_tx(self, msg):
        try:
            self.serial.write((msg.data + '\n').encode())
        except (serial.SerialException, AttributeError, OSError):
            pass  # ESP32 unplugged: the tile is resent later by map_tiler's refresh

    def on_cmd_vel(self, msg):
        v = msg.linear.x
        w = msg.angular.z
        left = v - w * self.track_width / 2.0
        right = v + w * self.track_width / 2.0
        # Scale both tracks together so the turn radius is kept when a track saturates
        biggest = max(abs(left), abs(right))
        if biggest > self.max_speed:
            left *= self.max_speed / biggest
            right *= self.max_speed / biggest
        self.target_left, self.target_right = left, right
        self.last_cmd_time = self.get_clock().now()

    def on_hold(self, msg):
        self.hold_until = time.time() + max(0.0, msg.data)

    def send_command(self):
        age = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e9
        if age > self.cmd_timeout or time.time() < self.hold_until:
            self.target_left = self.target_right = 0.0
        line = f'V {round(self.target_left * 1000)} {round(self.target_right * 1000)}\n'
        try:
            self.serial.write(line.encode())
        except (serial.SerialException, AttributeError, OSError):
            pass  # read_serial notices the silence and reconnects

    def read_serial(self):
        silent = (self.get_clock().now() - self.last_rx).nanoseconds / 1e9
        if silent > self.reconnect_after:
            self.get_logger().warn(f'No data from the ESP32 for {silent:.1f} s, reconnecting')
            self.open_serial()
            return
        try:
            self.buffer += self.serial.read(self.serial.in_waiting or 1)
        except (serial.SerialException, AttributeError, OSError):
            return  # cable unplugged: the silence check above reconnects
        while b'\n' in self.buffer:
            raw, self.buffer = self.buffer.split(b'\n', 1)
            parts = raw.decode(errors='ignore').split()
            if len(parts) == 6 and parts[0] == 'E':
                try:
                    counts = int(parts[2]), int(parts[3])
                    speeds = int(parts[4]) / 1000.0, int(parts[5]) / 1000.0
                except ValueError:
                    continue
                self.last_rx = self.get_clock().now()
                self.update_odometry(counts, speeds)
            elif len(parts) == 8 and parts[0] == 'I':
                try:
                    values = [int(p) / 1000.0 for p in parts[2:]]
                except ValueError:
                    continue
                self.publish_imu(values[:3], values[3:])
            elif parts and parts[0] in ('O', 'F', 'Q'):
                self.rx_pub.publish(String(data=' '.join(parts)))
            elif parts and parts[0] == '#':
                self.get_logger().info('ESP32: ' + ' '.join(parts[1:]))
                self.rx_pub.publish(String(data=' '.join(parts)))
                if self.turn_pulses and 'gyro calibrated' in raw.decode(errors='ignore'):
                    self.on_esp32_tx(String(data=self.turn_pulses))   # after each reset

    def publish_imu(self, gyro, accel):
        imu = Imu()
        imu.header.stamp = self.get_clock().now().to_msg()
        imu.header.frame_id = self.imu_frame
        imu.orientation_covariance[0] = -1.0  # the MPU-6050 gives no orientation
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = gyro
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = accel
        for i in (0, 4, 8):
            imu.angular_velocity_covariance[i] = 0.0004   # (0.02 rad/s)^2
            imu.linear_acceleration_covariance[i] = 0.04  # (0.2 m/s^2)^2
        self.imu_pub.publish(imu)

    def update_odometry(self, counts, speeds):
        if self.last_counts is None:
            self.last_counts = counts
            return
        d_left = (counts[0] - self.last_counts[0]) / self.counts_per_meter_left
        d_right = (counts[1] - self.last_counts[1]) / self.counts_per_meter_right
        self.last_counts = counts

        d = (d_left + d_right) / 2.0
        d_theta = (d_right - d_left) / self.track_width
        # Midpoint integration: move along the average heading of this step
        self.x += d * math.cos(self.theta + d_theta / 2.0)
        self.y += d * math.sin(self.theta + d_theta / 2.0)
        self.theta = math.atan2(math.sin(self.theta + d_theta), math.cos(self.theta + d_theta))

        stamp = self.get_clock().now().to_msg()
        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = (speeds[0] + speeds[1]) / 2.0
        odom.twist.twist.angular.z = (speeds[1] - speeds[0]) / self.track_width
        # Tracks slip, so trust the heading less than the distance
        odom.pose.covariance[0] = odom.pose.covariance[7] = 0.01
        odom.pose.covariance[35] = 0.05
        odom.twist.covariance[0] = 0.01
        odom.twist.covariance[7] = 0.001  # tracks cannot slide sideways
        odom.twist.covariance[35] = 0.05
        self.odom_pub.publish(odom)

        if self.tf_broadcaster:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.odom_frame
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x = self.x
            tf.transform.translation.y = self.y
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf)

    def destroy_node(self):
        try:
            self.serial.write(b'S\n')
            self.serial.close()
        except (serial.SerialException, AttributeError, OSError):
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = BaseBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
