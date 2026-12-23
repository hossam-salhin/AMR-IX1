#!/usr/bin/env python3
import time
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty


class EstopGateNode(Node):
    """
    Software latching E-stop gate for simulation and supervisory control.

    When latched:
      - Blocks forwarding from cmd_vel_in -> cmd_vel_out
      - Continuously publishes zero Twist on both cmd_vel_out and cmd_vel_in
        (active zero-override) until an explicit reset is received.

    NOTE: On real hardware, physical safety MUST NOT rely on WiFi, MQTT, or ROS.
    The real robot must use a physical NC power cutoff switch and an ESP32
    hardware watchdog timer.
    """

    def __init__(self):
        super().__init__("amr_estop_gate")

        self.declare_parameter("cmd_vel_in_topic", "/cmd_vel")
        self.declare_parameter("cmd_vel_out_topic", "/cmd_vel_safe")
        self.declare_parameter("estop_topic", "/estop")
        self.declare_parameter("estop_reset_topic", "/estop/reset")
        self.declare_parameter("estop_state_topic", "/estop/state")
        self.declare_parameter("hw_estop_topic", "/estop/hw_active")
        self.declare_parameter("mission_heartbeat_topic", "/mission/heartbeat")
        self.declare_parameter("mission_watchdog_timeout_sec", 3.0)
        self.declare_parameter("zero_publish_hz", 20.0)

        self.cmd_in_topic = str(self.get_parameter("cmd_vel_in_topic").value)
        self.cmd_out_topic = str(self.get_parameter("cmd_vel_out_topic").value)
        estop_topic = str(self.get_parameter("estop_topic").value)
        reset_topic = str(self.get_parameter("estop_reset_topic").value)
        state_topic = str(self.get_parameter("estop_state_topic").value)
        hw_estop_topic = str(self.get_parameter("hw_estop_topic").value)
        zero_hz = float(self.get_parameter("zero_publish_hz").value)

        self.latched = False
        hb_topic = str(self.get_parameter("mission_heartbeat_topic").value)
        self.mission_wd_timeout = max(0.5, float(self.get_parameter("mission_watchdog_timeout_sec").value))
        self.mission_seen = False
        self.last_mission_hb = 0.0
        self.hw_estop_active = False

        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.cmd_out_pub = self.create_publisher(Twist, self.cmd_out_topic, 10)
        # Active zero-override publisher on cmd_in_topic when E-stop is latched
        self.cmd_override_pub = self.create_publisher(Twist, self.cmd_in_topic, 10)
        self.state_pub = self.create_publisher(Bool, state_topic, latched_qos)

        self.create_subscription(Twist, self.cmd_in_topic, self._cmd_vel_cb, 10)
        self.create_subscription(Bool, estop_topic, self._estop_cb, 10)
        self.create_subscription(Empty, reset_topic, self._reset_cb, 10)
        self.create_subscription(Bool, hw_estop_topic, self._hw_estop_cb, 10)
        self.create_subscription(Bool, hb_topic, self._mission_hb_cb, 10)

        self.create_timer(1.0 / max(5.0, zero_hz), self._watchdog_tick)
        self._publish_state()

        self.get_logger().info(
            f"EstopGateNode ready ({self.cmd_in_topic} -> {self.cmd_out_topic}, latched=False)"
        )

    def _publish_state(self):
        msg = Bool()
        msg.data = self.latched
        self.state_pub.publish(msg)

    def _publish_zero(self):
        zero = Twist()
        self.cmd_out_pub.publish(zero)
        self.cmd_override_pub.publish(zero)

    def _estop_cb(self, msg: Bool):
        if msg.data and not self.latched:
            self.latched = True
            self._publish_zero()
            self._publish_state()
            self.get_logger().error("E-STOP LATCHED! Velocity zeroed. Explicit reset required.")
        elif not msg.data and self.latched:
            if self.hw_estop_active:
                self.get_logger().warning("Cannot unlatch via /estop=False while /estop/hw_active is True.")
                return
            # Allow explicit False on /estop to unlatch as well
            self.latched = False
            self._publish_state()
            self.get_logger().warning("E-STOP UNLATCHED via /estop=False.")

    def _hw_estop_cb(self, msg: Bool):
        active = bool(msg.data)
        self.hw_estop_active = active
        if active and not self.latched:
            self.latched = True
            self._publish_zero()
            self._publish_state()
            self.get_logger().error("HARDWARE E-STOP LATCHED (/estop/hw_active=True)! Velocity zeroed.")

    def _reset_cb(self, _msg: Empty):
        if self.latched:
            if self.hw_estop_active:
                self.get_logger().warning("Cannot unlatch via /estop/reset while /estop/hw_active is True.")
                return
            self.latched = False
            self._publish_state()
            self.get_logger().warning("E-STOP UNLATCHED via /estop/reset.")

    def _cmd_vel_cb(self, msg: Twist):
        if self.latched:
            self._publish_zero()
            return
        self.cmd_out_pub.publish(msg)

    def _mission_hb_cb(self, msg: Bool):
        if msg.data:
            self.mission_seen = True
            self.last_mission_hb = time.monotonic()

    def _watchdog_tick(self):
        if self.mission_seen and not self.latched:
            age = time.monotonic() - self.last_mission_hb
            if age > self.mission_wd_timeout:
                self.latched = True
                self.mission_seen = False
                self._publish_zero()
                self._publish_state()
                self.get_logger().error(
                    f"MISSION WATCHDOG TRIPPED! No heartbeat for {age:.1f}s. Velocity zeroed. Explicit reset required."
                )
        if self.latched:
            self._publish_zero()


def main(args=None):
    rclpy.init(args=args)
    node = EstopGateNode()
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
