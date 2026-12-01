import math
import random
from typing import List, Tuple

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import Float32
import tf2_ros
from tf2_msgs.msg import TFMessage


class GasSimNode(Node):
    def __init__(self):
        super().__init__("gas_sim_node")

        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("gas_topic", "/gas/ch4")
        self.declare_parameter("publish_rate_hz", 2.0)
        self.declare_parameter("baseline_ppm", 12.0)
        self.declare_parameter("noise_std_ppm", 0.8)
        self.declare_parameter("leak_names", ["valve_1_flange", "pump_2_seal"])
        self.declare_parameter("leak_x", [18.64, 26.67])
        self.declare_parameter("leak_y", [28.06, 13.49])
        self.declare_parameter("leak_peak_ppm", [85.0, 42.0])
        self.declare_parameter("leak_sigma_m", [2.5, 2.0])

        self.map_frame = str(self.get_parameter("map_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        gas_topic = str(self.get_parameter("gas_topic").value)
        rate_hz = float(self.get_parameter("publish_rate_hz").value)
        self.baseline = float(self.get_parameter("baseline_ppm").value)
        self.noise_std = float(self.get_parameter("noise_std_ppm").value)

        names = list(self.get_parameter("leak_names").value)
        xs = list(self.get_parameter("leak_x").value)
        ys = list(self.get_parameter("leak_y").value)
        peaks = list(self.get_parameter("leak_peak_ppm").value)
        sigmas = list(self.get_parameter("leak_sigma_m").value)

        self.leaks: List[Tuple[str, float, float, float, float]] = []
        for i in range(min(len(xs), len(ys), len(peaks), len(sigmas))):
            name = str(names[i]) if i < len(names) else f"leak_{i}"
            self.leaks.append(
                (name, float(xs[i]), float(ys[i]), float(peaks[i]), max(0.1, float(sigmas[i])))
            )

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.cached_static_tfs = []
        self.last_clock_ns = None

        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        static_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(TFMessage, "/tf_static", self._tf_static_cb, static_qos)
        self.create_subscription(TFMessage, "/tf", self._tf_cb, 10)
        self.pub = self.create_publisher(Float32, gas_topic, 10)

        period = 1.0 / max(0.2, rate_hz)
        self.create_timer(period, self._timer_cb)
        self.get_logger().info(
            f"GasSimNode started on {gas_topic} ({len(self.leaks)} leak sources loaded)"
        )

    def _tf_static_cb(self, msg: TFMessage):
        for tr in msg.transforms:
            self.cached_static_tfs.append(tr)

    def _tf_cb(self, msg: TFMessage):
        if not msg.transforms:
            return
        stamp = msg.transforms[0].header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if self.last_clock_ns is not None and stamp_ns < (self.last_clock_ns - 5_000_000_000):
            self.tf_buffer.clear()
            for tr in self.cached_static_tfs:
                self.tf_buffer.set_transform_static(tr, "bag_loop_restore")
        self.last_clock_ns = stamp_ns

    def _timer_cb(self):
        ppm = self.baseline
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.02),
            )
            rx = tf.transform.translation.x
            ry = tf.transform.translation.y
            for _, lx, ly, peak, sigma in self.leaks:
                d2 = (rx - lx) ** 2 + (ry - ly) ** 2
                ppm += peak * math.exp(-d2 / (2.0 * sigma * sigma))
        except Exception:
            pass

        ppm += random.gauss(0.0, self.noise_std)
        msg = Float32()
        msg.data = round(max(0.0, ppm), 2)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GasSimNode()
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