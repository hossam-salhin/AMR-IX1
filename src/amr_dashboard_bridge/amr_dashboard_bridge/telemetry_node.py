import json
import math
import random
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
import paho.mqtt.client as mqtt


def quaternion_to_yaw(q):
    """تحويل زاوية الدوران من Quaternion إلى Euler Yaw بالراديان"""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class AMRTelemetryBridge(Node):
    def __init__(self):
        super().__init__('amr_telemetry_bridge')

        # الاتصال بسيرفر Mosquitto المحلي
        self.mqtt_client = mqtt.Client()
        self.mqtt_client.connect('localhost', 1883, 60)
        self.mqtt_client.loop_start()

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.battery = 100.0

        # الاشتراك في إحداثيات الروبوت من ROS 2
        self.odom_sub = self.create_subscription(
            Odometry,
            '/diff_drive_controller/odom',
            self.odom_callback,
            10
        )

        # نشر البيانات إلى الـ Dashboard بتردد 10Hz
        self.timer = self.create_timer(0.1, self.publish_telemetry)
        self.get_logger().info('AMR-IX1 Telemetry Bridge started and publishing to MQTT!')

    def odom_callback(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = quaternion_to_yaw(msg.pose.pose.orientation)

    def publish_telemetry(self):
        # محاكاة قراءة الغاز والبطارية مؤقتاً لحين ربط الـ ESP32
        simulated_ch4 = round(15.0 + random.uniform(-2.0, 5.0), 1)
        self.battery = max(0.0, round(self.battery - 0.001, 2))

        payload = {
            'pose': {
                'x': round(self.x, 3),
                'y': round(self.y, 3),
                'yaw': round(self.yaw, 3)
            },
            'battery': self.battery,
            'gas': {
                'ch4': simulated_ch4
            }
        }
        self.mqtt_client.publish('amr_ix1/telemetry', json.dumps(payload))


def main(args=None):
    rclpy.init(args=args)
    node = AMRTelemetryBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.mqtt_client.loop_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()