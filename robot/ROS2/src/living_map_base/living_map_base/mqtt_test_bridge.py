"""TEST ONLY: publish the Writer's live map straight to an MQTT broker for the Command Post.

In the real system the map goes Writer ESP32 -> beacons -> PEB-Inside -> PEB-Outside -> MQTT, and the
challenge forbids a direct robot <-> Command Post link. Until the beacons and PEB exist, this node
plays PEB-Outside: it takes the same tile and pose lines map_tiler sends to the ESP32 (/esp32_tx)
and publishes them in exactly the format of CommandPost/MQTT_PROTOCOL.md, so the Command Post does
not change when the real PEB takes over.
"""

import base64
import json

import paho.mqtt.client as mqtt
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class MqttTestBridge(Node):

    def __init__(self):
        super().__init__('mqtt_test_bridge')
        self.host = self.declare_parameter('broker_host', 'localhost').value
        self.port = self.declare_parameter('broker_port', 1883).value
        self.prefix = self.declare_parameter('topic_prefix', 'livingmap/peb1').value
        self.writer_id = self.declare_parameter('writer_id', 1).value

        try:  # paho-mqtt 2.x needs the callback API version, 1.x does not know it
            self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1, client_id='living-map-test-bridge')
        except AttributeError:
            self.client = mqtt.Client(client_id='living-map-test-bridge')
        self.client.will_set(f'{self.prefix}/online', 'offline', qos=1, retain=True)
        self.client.on_connect = self.on_connect
        self.client.connect_async(self.host, self.port, keepalive=10)
        self.client.loop_start()

        self.create_subscription(String, 'esp32_tx', self.on_line, 100)
        self.create_timer(10.0, self.heartbeat)
        self.get_logger().warn('TEST bridge: publishing the map directly to MQTT, bypassing beacons and PEB')

    def on_connect(self, client, userdata, flags, rc):
        if rc != 0:
            self.get_logger().error(f'MQTT connection refused ({rc})')
            return
        self.get_logger().info(f'connected to the broker {self.host}:{self.port}, prefix {self.prefix}')
        self.publish('online', 'online', retain=True)
        # No GPS in this test: the Command Post shows the PEB without a fix and uses the local frame
        self.publish('peb', {'fix': False, 'psi_deg': 0.0, 'inside_ok': True}, retain=True)
        self.heartbeat()

    def publish(self, kind, payload, retain=False):
        text = payload if isinstance(payload, str) else json.dumps(payload)
        self.client.publish(f'{self.prefix}/{kind}', text, qos=0, retain=retain)

    def heartbeat(self):
        self.publish('status', {'kind': 'heartbeat', 'robot': self.writer_id})

    def on_line(self, msg):
        parts = msg.data.split()
        try:
            if parts[0] == 'T' and len(parts) == 5:
                cells = base64.b64encode(bytes.fromhex(parts[4])).decode()
                self.publish('map', {'writer': self.writer_id, 'tx': int(parts[1]), 'ty': int(parts[2]),
                                     'ver': int(parts[3]), 'cells': cells})
            elif parts[0] == 'P' and len(parts) == 5:
                self.publish('pose', {'writer': self.writer_id, 'x': int(parts[1]) / 100.0,
                                      'y': int(parts[2]) / 100.0, 'yaw_deg': int(parts[3]) / 100.0,
                                      't_s': int(parts[4])})
        except (ValueError, IndexError):
            pass

    def destroy_node(self):
        self.publish('online', 'offline', retain=True)
        self.client.loop_stop()
        self.client.disconnect()
        super().destroy_node()


def main():
    rclpy.init()
    node = MqttTestBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
