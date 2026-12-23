import json

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String


class BatterySimNode(Node):
    def __init__(self):
        super().__init__("battery_sim_node")

        self.declare_parameter("odom_topic", "/diff_drive_controller/odom")
        self.declare_parameter("battery_topic", "/battery_state")
        self.declare_parameter("publish_rate_hz", 2.0)
        self.declare_parameter("full_voltage", 42.0)
        self.declare_parameter("empty_voltage", 33.0)
        self.declare_parameter("capacity_ah", 4.4)
        self.declare_parameter("idle_current_a", 0.8)
        self.declare_parameter("linear_current_gain", 4.5)
        self.declare_parameter("angular_current_gain", 1.5)
        self.declare_parameter("initial_percentage", 0.98)
        self.declare_parameter("charge_current_a", 2.5)
        self.declare_parameter("mission_status_topic", "/mission/status")

        odom_topic = str(self.get_parameter("odom_topic").value)
        battery_topic = str(self.get_parameter("battery_topic").value)
        rate_hz = float(self.get_parameter("publish_rate_hz").value)

        self.v_full = float(self.get_parameter("full_voltage").value)
        self.v_empty = float(self.get_parameter("empty_voltage").value)
        self.capacity_ah = max(0.1, float(self.get_parameter("capacity_ah").value))
        self.i_idle = float(self.get_parameter("idle_current_a").value)
        self.k_lin = float(self.get_parameter("linear_current_gain").value)
        self.k_ang = float(self.get_parameter("angular_current_gain").value)

        init_pct = float(self.get_parameter("initial_percentage").value)
        self.soc = max(0.0, min(1.0, init_pct))
        self.remaining_ah = self.soc * self.capacity_ah

        self.charge_current_a = max(0.1, float(self.get_parameter("charge_current_a").value))
        mission_status_topic = str(self.get_parameter("mission_status_topic").value)
        self.is_docked = False
        self.vx = 0.0
        self.wz = 0.0
        self.last_time = self.get_clock().now()

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        status_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(Odometry, odom_topic, self._odom_cb, qos)
        self.create_subscription(String, mission_status_topic, self._mission_status_cb, status_qos)
        self.pub = self.create_publisher(BatteryState, battery_topic, 10)

        period = 1.0 / max(0.2, rate_hz)
        self.create_timer(period, self._timer_cb)
        self.get_logger().info(
            f"BatterySimNode started on {battery_topic} (initial SoC={self.soc * 100.0:.1f}%)"
        )

    def _mission_status_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.is_docked = str(data.get("state", "")).strip().lower() == "docked"
        except Exception:
            pass

    def _odom_cb(self, msg: Odometry):
        self.vx = abs(msg.twist.twist.linear.x)
        self.wz = abs(msg.twist.twist.angular.z)

    def _timer_cb(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now
        if dt < 0.0 or dt > 5.0:
            dt = 0.0

        if self.is_docked:
            if self.remaining_ah < self.capacity_ah - 1e-4:
                self.remaining_ah = min(self.capacity_ah, self.remaining_ah + (self.charge_current_a * dt) / 3600.0)
                msg_current = self.charge_current_a
                ps_status = BatteryState.POWER_SUPPLY_STATUS_CHARGING
            else:
                self.remaining_ah = self.capacity_ah
                msg_current = 0.0
                ps_status = BatteryState.POWER_SUPPLY_STATUS_FULL
        else:
            current_a = self.i_idle + self.k_lin * self.vx + self.k_ang * self.wz
            self.remaining_ah = max(0.0, self.remaining_ah - (current_a * dt) / 3600.0)
            msg_current = -current_a
            ps_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING

        self.soc = self.remaining_ah / self.capacity_ah
        voltage = self.v_empty + self.soc * (self.v_full - self.v_empty)

        msg = BatteryState()
        msg.header.stamp = now.to_msg()
        msg.voltage = round(voltage, 2)
        msg.current = round(msg_current, 2)
        msg.charge = round(self.remaining_ah, 3)
        msg.capacity = round(self.capacity_ah, 3)
        msg.design_capacity = round(self.capacity_ah, 3)
        msg.percentage = round(self.soc, 4)  # ROS BatteryState standard: 0.0 to 1.0
        msg.power_supply_status = ps_status
        msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_GOOD
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        msg.present = True

        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = BatterySimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()