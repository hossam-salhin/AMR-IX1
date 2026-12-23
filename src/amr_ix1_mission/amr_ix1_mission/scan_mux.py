"""Dynamic LiDAR scan mux: bypasses arm box filter when arm is stowed or docking."""
import json

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class ScanMuxNode(Node):
    def __init__(self) -> None:
        super().__init__('scan_mux')
        self.declare_parameter('raw_scan_topic', '/lidar')
        self.declare_parameter('filtered_scan_topic', '/lidar_box_filtered')
        self.declare_parameter('output_scan_topic', '/lidar_filtered')
        self.declare_parameter('mission_status_topic', '/mission/status')

        raw_topic = str(self.get_parameter('raw_scan_topic').value)
        filt_topic = str(self.get_parameter('filtered_scan_topic').value)
        out_topic = str(self.get_parameter('output_scan_topic').value)
        status_topic = str(self.get_parameter('mission_status_topic').value)

        # Safe default: use filtered scan until arm is explicitly stowed / docking.
        self.bypass_filter = False
        self._last_mode = 'filtered'

        status_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.pub = self.create_publisher(LaserScan, out_topic, qos_profile_sensor_data)
        self.create_subscription(LaserScan, raw_topic, self._raw_cb, qos_profile_sensor_data)
        self.create_subscription(LaserScan, filt_topic, self._filtered_cb, qos_profile_sensor_data)
        self.create_subscription(String, status_topic, self._status_cb, status_qos)

        self.get_logger().info(
            f'scan_mux active: raw={raw_topic}, filtered={filt_topic} -> {out_topic} '
            f'(default=filtered, bypass on stowed/docking)'
        )

    def _status_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        arm_state = str(data.get('arm_state', '')).strip().lower()
        state = str(data.get('state', '')).strip().lower()
        self.bypass_filter = (arm_state == 'stowed') or (state in ('docking', 'docked'))
        mode = 'raw_360' if self.bypass_filter else 'filtered'
        if mode != self._last_mode:
            self._last_mode = mode
            self.get_logger().info(
                f'scan_mux switched to {mode} (state={state or "?"}, arm_state={arm_state or "?"})'
            )

    def _raw_cb(self, msg: LaserScan) -> None:
        if self.bypass_filter:
            self.pub.publish(msg)

    def _filtered_cb(self, msg: LaserScan) -> None:
        if not self.bypass_filter:
            self.pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ScanMuxNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
