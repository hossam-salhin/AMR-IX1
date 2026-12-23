from collections import deque
import json
import math
import os
import time
from typing import Any, Dict, List, Optional

from ament_index_python.packages import get_package_share_directory
import paho.mqtt.client as mqtt
import rclpy
from nav_msgs.msg import Odometry, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, JointState
from std_msgs.msg import Bool, Float32, String
import tf2_ros
from tf2_msgs.msg import TFMessage
import yaml


def quaternion_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def make_mqtt_client(client_id: str) -> mqtt.Client:
    if hasattr(mqtt, "CallbackAPIVersion"):
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
    return mqtt.Client(client_id=client_id)


def resolve_waypoints_path(waypoints_file: str) -> str:
    expanded = os.path.expanduser(waypoints_file)
    if os.path.isabs(expanded) and os.path.exists(expanded):
        return expanded
    pkg_share = get_package_share_directory("amr_ix1_mission")
    return os.path.join(pkg_share, "config", expanded)


class AMRTelemetryBridge(Node):
    def __init__(self):
        super().__init__("amr_telemetry_bridge")

        # Parameters
        self.declare_parameter("robot_id", "ix1")
        self.declare_parameter("mqtt_host", "localhost")
        self.declare_parameter("mqtt_port", 1883)
        self.declare_parameter("mqtt_username", "")
        self.declare_parameter("mqtt_password", "")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("odom_topic", "/diff_drive_controller/odom")
        self.declare_parameter("joint_states_topic", "/joint_states")
        self.declare_parameter("plan_topic", "/plan")
        self.declare_parameter("gas_topic", "/gas/ch4")
        self.declare_parameter("battery_topic", "/battery_state")
        self.declare_parameter("mission_status_topic", "/mission/status")
        self.declare_parameter("mission_waypoints_topic", "/mission/waypoints")
        self.declare_parameter("alerts_topic", "/events/alerts")
        self.declare_parameter("cmd_raw_topic", "/dashboard/cmd_raw")
        self.declare_parameter("bridge_status_topic", "/bridge/mqtt_connected")
        self.declare_parameter("ai_status_topic", "/ai/status")
        self.declare_parameter("ai_result_topic", "/ai/result")
        self.declare_parameter("inspection_readings_topic", "/inspection/readings")
        self.declare_parameter("cam_joint_name", "cam_stand_joint")
        self.declare_parameter("waypoints_file", "inspection_waypoints_cell_centers.yaml")
        self.declare_parameter("pose_rate_hz", 10.0)
        self.declare_parameter("joints_rate_hz", 10.0)
        self.declare_parameter("sensors_rate_hz", 2.0)

        self.robot_id = str(self.get_parameter("robot_id").value)
        self.mqtt_host = str(self.get_parameter("mqtt_host").value)
        self.mqtt_port = int(self.get_parameter("mqtt_port").value)
        mqtt_user = str(self.get_parameter("mqtt_username").value)
        mqtt_pass = str(self.get_parameter("mqtt_password").value)
        self.map_frame = str(self.get_parameter("map_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)

        odom_topic = str(self.get_parameter("odom_topic").value)
        joint_topic = str(self.get_parameter("joint_states_topic").value)
        plan_topic = str(self.get_parameter("plan_topic").value)
        gas_topic = str(self.get_parameter("gas_topic").value)
        battery_topic = str(self.get_parameter("battery_topic").value)
        mission_status_topic = str(self.get_parameter("mission_status_topic").value)
        mission_waypoints_topic = str(self.get_parameter("mission_waypoints_topic").value)
        alerts_topic = str(self.get_parameter("alerts_topic").value)
        cmd_raw_topic = str(self.get_parameter("cmd_raw_topic").value)
        bridge_status_topic = str(self.get_parameter("bridge_status_topic").value)
        ai_status_topic = str(self.get_parameter("ai_status_topic").value)
        ai_result_topic = str(self.get_parameter("ai_result_topic").value)
        inspection_readings_topic = str(self.get_parameter("inspection_readings_topic").value)
        self.cam_joint_name = str(self.get_parameter("cam_joint_name").value)
        waypoints_file = str(self.get_parameter("waypoints_file").value)

        pose_rate = float(self.get_parameter("pose_rate_hz").value)
        joints_rate = float(self.get_parameter("joints_rate_hz").value)
        sensors_rate = float(self.get_parameter("sensors_rate_hz").value)

        self.base_topic = f"amr_ix1/{self.robot_id}"
        self.last_ai_status_sig = None
        self.last_ai_status_payload = None

        # Fallback waypoints from YAML (overridden if /mission/waypoints publishes)
        self.stations: List[Dict[str, Any]] = self._load_stations(waypoints_file)

        # State buffers (populated solely from ROS topics)
        self.pose_x = 0.0
        self.pose_y = 0.0
        self.pose_yaw = 0.0
        self.has_pose = False
        self.last_tf_wall_time = 0.0

        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.vx = 0.0
        self.wz = 0.0
        self.has_odom = False

        self.cam_pitch = 0.0
        self.arm_joints: Dict[str, float] = {
            "shoulder": 0.0,
            "elbow": 0.0,
            "wrist": 0.0,
            "cam_box_angle": 0.0,
        }
        self.wheels: Dict[str, Dict[str, float]] = {}
        self.has_joints = False

        self.ch4_ppm: Optional[float] = None
        self.battery_pct: Optional[float] = None
        self.battery_v: Optional[float] = None

        self.last_plan_sig: Optional[tuple] = None
        self.external_mission_active = False
        self.last_mission_sig: Optional[tuple] = None
        self.inferred_station_idx = 0
        self.stopped_since_wall: Optional[float] = None

        # TF2 + static TF cache for clean bag loop rollover
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.cached_static_tfs: List[Any] = []
        self.last_odom_stamp_ns: Optional[int] = None

        static_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(TFMessage, "/tf_static", self._tf_static_cb, static_qos)

        # Bridge health & command publishers
        self.bridge_status_pub = self.create_publisher(Bool, bridge_status_topic, 10)
        self.cmd_raw_pub = self.create_publisher(String, cmd_raw_topic, 10)

        # MQTT setup — non-blocking connect_async survives broker down at startup
        self.mqtt_connected = False
        self._offline_event_buffer = deque(maxlen=200)
        self._publish_bridge_status(False)

        self.mqtt_client = make_mqtt_client(f"amr_ix1_bridge_{self.robot_id}")
        if mqtt_user:
            self.mqtt_client.username_pw_set(mqtt_user, mqtt_pass)

        will_payload = json.dumps({"v": 1, "ts": round(time.time(), 3), "state": "offline"})
        self.mqtt_client.will_set(
            f"{self.base_topic}/status", payload=will_payload, qos=1, retain=True
        )
        self.mqtt_client.on_connect = self._on_mqtt_connect
        self.mqtt_client.on_disconnect = self._on_mqtt_disconnect
        self.mqtt_client.on_message = self._on_mqtt_message
        self.mqtt_client.reconnect_delay_set(min_delay=1, max_delay=10)
        self.mqtt_client.connect_async(self.mqtt_host, self.mqtt_port, 60)
        self.mqtt_client.loop_start()

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.create_subscription(Odometry, odom_topic, self._odom_cb, qos)
        self.create_subscription(JointState, joint_topic, self._joints_cb, qos)
        self.create_subscription(Path, plan_topic, self._plan_cb, qos)
        self.create_subscription(Float32, gas_topic, self._gas_cb, qos)
        self.create_subscription(BatteryState, battery_topic, self._battery_cb, qos)
        self.create_subscription(String, mission_status_topic, self._mission_status_cb, qos)
        self.create_subscription(String, mission_waypoints_topic, self._mission_waypoints_cb, qos)
        self.create_subscription(String, alerts_topic, self._alerts_cb, qos)
        self.create_subscription(String, ai_status_topic, self._ai_status_cb, qos)
        self.create_subscription(String, ai_result_topic, self._ai_result_cb, qos)
        self.create_subscription(String, inspection_readings_topic, self._inspection_readings_cb, qos)

        self.create_timer(1.0 / max(0.5, pose_rate), self._publish_pose)
        self.create_timer(1.0 / max(0.5, joints_rate), self._publish_joints)
        self.create_timer(1.0 / max(0.2, sensors_rate), self._publish_sensors)
        self.create_timer(0.5, self._update_inferred_mission)

        self.get_logger().info(
            f"AMRTelemetryBridge v1 started (base={self.base_topic}, TF={self.map_frame}->{self.base_frame})"
        )

    def _now_ts(self) -> float:
        return round(time.time(), 3)

    def _publish_bridge_status(self, connected: bool):
        st_msg = Bool()
        st_msg.data = connected
        if rclpy.ok():
            try:
                self.bridge_status_pub.publish(st_msg)
            except Exception:
                pass

    def _load_stations(self, waypoints_file: str) -> List[Dict[str, Any]]:
        try:
            path = resolve_waypoints_path(waypoints_file)
            with open(path, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
            raw_stations = data.get("stations", {})
            stations = []
            for idx, (name, cfg) in enumerate(raw_stations.items()):
                arm_blk = cfg.get("arm") if isinstance(cfg.get("arm"), dict) else {}
                shoulder = float(arm_blk.get("shoulder", cfg.get("shoulder_joint", 0.0)))
                elbow = float(arm_blk.get("elbow", cfg.get("elbow_joint", 0.0)))
                wrist = float(arm_blk.get("wrist", cfg.get("cam_stand_joint", 0.0)))
                cam_box_angle = float(cfg.get("cam_box_angle", cfg.get("cam_box_joint", 0.0)))
                dwell = float(cfg.get("dwell", 2.0))
                if "camera_pitch" in cfg:
                    cam_pitch = float(cfg["camera_pitch"])
                elif arm_blk or "cam_stand_joint" in cfg:
                    cam_pitch = wrist - 1.047
                else:
                    cam_pitch = 0.0
                stations.append(
                    {
                        "index": idx,
                        "name": name,
                        "x": round(float(cfg.get("x", 0.0)), 3),
                        "y": round(float(cfg.get("y", 0.0)), 3),
                        "yaw": round(float(cfg.get("yaw", 0.0)), 3),
                        "arm": {
                            "shoulder": round(shoulder, 4),
                            "elbow": round(elbow, 4),
                            "wrist": round(wrist, 4),
                        },
                        "cam_box_angle": round(cam_box_angle, 4),
                        "dwell": round(dwell, 2),
                        "camera_pitch": round(cam_pitch, 3),
                    }
                )
            return stations
        except Exception as exc:
            self.get_logger().warning(f"Could not load fallback waypoints '{waypoints_file}': {exc}")
            return []

    def _publish_waypoints(self, client=None):
        target = client or self.mqtt_client
        payload = {
            "v": 1,
            "ts": self._now_ts(),
            "frame": self.map_frame,
            "total": len(self.stations),
            "stations": self.stations,
        }
        target.publish(f"{self.base_topic}/mission/waypoints", json.dumps(payload), qos=1, retain=True)

    def _infer_arm_state(self) -> str:
        if not self.has_joints:
            return "unknown"
        if all(abs(val) <= 0.02 for val in self.arm_joints.values()):
            return "stowed"
        return "deployed"

    def _publish_mission_status(
        self,
        state: str,
        station: str,
        index: int,
        total: int,
        progress: float,
        arm_state: Optional[str] = None,
        phase: Optional[str] = None,
    ):
        if not self.mqtt_connected:
            return
        resolved_arm_state = arm_state or self._infer_arm_state()
        resolved_phase = phase or state.upper()
        sig = (state, resolved_phase, resolved_arm_state, station, index, total, round(progress, 1))
        if sig == self.last_mission_sig:
            return
        self.last_mission_sig = sig

        payload = {
            "v": 1,
            "ts": self._now_ts(),
            "state": state,
            "phase": resolved_phase,
            "arm_state": resolved_arm_state,
            "station": station,
            "index": index,
            "total": total,
            "progress": round(progress, 1),
        }
        self.mqtt_client.publish(
            f"{self.base_topic}/mission/status", json.dumps(payload), qos=1, retain=True
        )

    def _ai_status_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warning(f"Invalid /ai/status JSON: {exc}")
            return
        if not isinstance(data, dict):
            self.get_logger().warning("Ignored non-object /ai/status payload")
            return

        data.setdefault("v", 1)
        sig_data = {k: v for k, v in data.items() if k != "ts"}
        sig = json.dumps(sig_data, sort_keys=True)
        if sig == self.last_ai_status_sig:
            return

        data.setdefault("ts", self._now_ts())
        payload = json.dumps(data)
        self.last_ai_status_sig = sig
        self.last_ai_status_payload = payload

        if self.mqtt_connected:
            self.mqtt_client.publish(
                f"{self.base_topic}/ai/status", payload, qos=1, retain=True
            )

    def _ai_result_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warning(f"Invalid /ai/result JSON: {exc}")
            return
        if not isinstance(data, dict):
            self.get_logger().warning("Ignored non-object /ai/result payload")
            return

        data.setdefault("v", 1)
        data.setdefault("ts", self._now_ts())
        if not self.mqtt_connected:
            return
        self.mqtt_client.publish(
            f"{self.base_topic}/ai/result", json.dumps(data), qos=1, retain=False
        )

    def _inspection_readings_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warning(f"Invalid /inspection/readings JSON: {exc}")
            return
        if not isinstance(data, dict):
            self.get_logger().warning("Ignored non-object /inspection/readings payload")
            return

        data.setdefault("v", 1)
        data.setdefault("ts", self._now_ts())
        if not self.mqtt_connected:
            self._offline_event_buffer.append((f"{self.base_topic}/inspection/readings", json.dumps(data)))
            return
        self.mqtt_client.publish(
            f"{self.base_topic}/inspection/readings", json.dumps(data), qos=1, retain=False
        )

    def _on_mqtt_connect(self, client, userdata, flags, reason_code, properties=None):
        rc_val = getattr(reason_code, "value", reason_code)
        if rc_val != 0:
            self.get_logger().error(f"MQTT connection rejected (code={reason_code})")
            return
        self.mqtt_connected = True
        self.last_mission_sig = None
        status_payload = json.dumps({"v": 1, "ts": self._now_ts(), "state": "online"})
        client.publish(f"{self.base_topic}/status", status_payload, qos=1, retain=True)
        self._publish_waypoints(client)
        if self.stations and not self.external_mission_active:
            self._publish_mission_status(
                state="idle",
                station=self.stations[0]["name"],
                index=0,
                total=len(self.stations),
                progress=0.0,
            )
        client.subscribe(f"{self.base_topic}/cmd/#", qos=1)
        flushed = 0
        while self._offline_event_buffer:
            ev_topic, ev_payload = self._offline_event_buffer.popleft()
            client.publish(ev_topic, ev_payload, qos=1, retain=False)
            flushed += 1
        if flushed:
            self.get_logger().info(f"Flushed {flushed} buffered offline event(s) to MQTT")
        last_ai_status = self.last_ai_status_payload
        if last_ai_status is not None:
            client.publish(f"{self.base_topic}/ai/status", last_ai_status, qos=1, retain=True)
        self._publish_bridge_status(True)
        self.get_logger().info(
            f"Connected to MQTT broker at {self.mqtt_host}:{self.mqtt_port}; subscribed to {self.base_topic}/cmd/#"
        )

    def _on_mqtt_disconnect(self, client, userdata, disconnect_flags, reason_code=None, properties=None):
        if self.mqtt_connected:
            self.get_logger().warning("Disconnected from MQTT broker; auto-reconnecting...")
        self.mqtt_connected = False
        self._publish_bridge_status(False)

    def _alerts_cb(self, msg: String):
        if not self.mqtt_connected:
            self._offline_event_buffer.append((f"{self.base_topic}/events/alerts", msg.data))
            return
        self.mqtt_client.publish(
            f"{self.base_topic}/events/alerts", msg.data, qos=1, retain=False
        )

    def _on_mqtt_message(self, client, userdata, mqtt_msg):
        topic = mqtt_msg.topic
        prefix = f"{self.base_topic}/"
        if not topic.startswith(prefix):
            return
        subtopic = topic[len(prefix):]
        if not subtopic.startswith("cmd/"):
            return
        try:
            raw_text = mqtt_msg.payload.decode("utf-8")
            parsed = json.loads(raw_text)
        except Exception as exc:
            self.get_logger().warning(f"Invalid JSON on {topic}: {exc}")
            return
        out = String()
        out.data = json.dumps({"subtopic": subtopic, "payload": parsed})
        self.cmd_raw_pub.publish(out)

    def _gas_cb(self, msg: Float32):
        self.ch4_ppm = round(float(msg.data), 2)

    def _battery_cb(self, msg: BatteryState):
        self.battery_v = round(float(msg.voltage), 2)
        pct = float(msg.percentage)
        self.battery_pct = round(pct * 100.0 if pct <= 1.0 else pct, 1)

    def _mission_waypoints_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            if isinstance(data.get("stations"), list):
                self.stations = data["stations"]
                if self.mqtt_connected:
                    self._publish_waypoints()
        except Exception as exc:
            self.get_logger().warning(f"Invalid /mission/waypoints JSON: {exc}")

    def _mission_status_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.external_mission_active = True
            self._publish_mission_status(
                state=str(data.get("state", "running")),
                station=str(data.get("station", "")),
                index=int(data.get("index", 0)),
                total=int(data.get("total", len(self.stations))),
                progress=float(data.get("progress", 0.0)),
                arm_state=str(data.get("arm_state", "")) or None,
                phase=str(data.get("phase", "")) or None,
            )
        except Exception as exc:
            self.get_logger().warning(f"Invalid /mission/status JSON: {exc}")

    def _joints_cb(self, msg: JointState):
        if not hasattr(self, "arm_joints"):
            self.arm_joints = {"shoulder": 0.0, "elbow": 0.0, "wrist": 0.0, "cam_box_angle": 0.0}
        arm_map = {
            "shoulder_joint": "shoulder",
            "elbow_joint": "elbow",
            "cam_stand_joint": "wrist",
            "wrist_joint": "wrist",
            "cam_box_joint": "cam_box_angle",
            "cam_box_angle": "cam_box_angle",
        }
        wheels: Dict[str, Dict[str, float]] = {}
        for idx, name in enumerate(msg.name):
            pos = msg.position[idx] if idx < len(msg.position) else 0.0
            vel = msg.velocity[idx] if idx < len(msg.velocity) else 0.0
            if name == self.cam_joint_name:
                self.cam_pitch = round(pos, 4)
            if name in arm_map:
                self.arm_joints[arm_map[name]] = round(pos, 4)
            else:
                wheels[name] = {"pos": round(pos, 4), "vel": round(vel, 4)}
        self.wheels = wheels
        self.has_joints = True
    def _update_inferred_mission(self):
        if self.external_mission_active or not self.stations or not self.has_pose:
            return

        total = len(self.stations)
        target = self.stations[self.inferred_station_idx]
        dist = math.hypot(self.pose_x - target["x"], self.pose_y - target["y"])

        is_stopped = abs(self.vx) < 0.015 and abs(self.wz) < 0.02
        now_wall = time.monotonic()
        if is_stopped:
            if self.stopped_since_wall is None:
                self.stopped_since_wall = now_wall
        else:
            self.stopped_since_wall = None

        settled_sec = (now_wall - self.stopped_since_wall) if self.stopped_since_wall is not None else 0.0

        if dist < 0.45 and settled_sec >= 0.25:
            state = "inspecting"
        elif not is_stopped:
            state = "navigating"
        else:
            state = "idle"

        completed = self.inferred_station_idx + (1.0 if state == "inspecting" else 0.0)
        progress = min(100.0, (completed / total) * 100.0)
        self._publish_mission_status(
            state=state,
            station=target["name"],
            index=self.inferred_station_idx,
            total=total,
            progress=progress,
        )

    def _tf_static_cb(self, msg: TFMessage):
        for tr in msg.transforms:
            self.cached_static_tfs.append(tr)

    def _odom_cb(self, msg: Odometry):
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if self.last_odom_stamp_ns is not None and stamp_ns < (self.last_odom_stamp_ns - 5_000_000_000):
            self.get_logger().info("Bag loop restarted: resetting TF2 buffer & restoring /tf_static")
            self.tf_buffer.clear()
            for tr in self.cached_static_tfs:
                self.tf_buffer.set_transform_static(tr, "bag_loop_restore")
            self.last_tf_wall_time = 0.0
            self.last_plan_sig = None
            self.inferred_station_idx = 0
        self.last_odom_stamp_ns = stamp_ns
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y
        self.odom_yaw = quaternion_to_yaw(msg.pose.pose.orientation)
        self.vx = msg.twist.twist.linear.x
        self.wz = msg.twist.twist.angular.z
        self.has_odom = True

    def _plan_cb(self, msg: Path):
        if not msg.poses:
            return

        sampled: List[Dict[str, float]] = []
        last_x = None
        last_y = None
        total = len(msg.poses)
        step = max(1, total // 120)

        for i in range(0, total, step):
            p = msg.poses[i].pose.position
            if last_x is None or math.hypot(p.x - last_x, p.y - last_y) >= 0.15 or i == total - 1:
                sampled.append({"x": round(p.x, 3), "y": round(p.y, 3)})
                last_x, last_y = p.x, p.y

        end_p = msg.poses[-1].pose.position
        if not sampled or (
            sampled[-1]["x"] != round(end_p.x, 3) or sampled[-1]["y"] != round(end_p.y, 3)
        ):
            sampled.append({"x": round(end_p.x, 3), "y": round(end_p.y, 3)})

        if not self.external_mission_active and self.stations:
            best_idx = min(
                range(len(self.stations)),
                key=lambda idx: math.hypot(
                    end_p.x - self.stations[idx]["x"], end_p.y - self.stations[idx]["y"]
                ),
            )
            self.inferred_station_idx = best_idx
            self.stopped_since_wall = None

        sig = (len(sampled), sampled[0]["x"], sampled[0]["y"], sampled[-1]["x"], sampled[-1]["y"])
        if sig == self.last_plan_sig:
            return
        self.last_plan_sig = sig

        if not self.mqtt_connected:
            return
        payload = {
            "v": 1,
            "ts": self._now_ts(),
            "frame": msg.header.frame_id or self.map_frame,
            "points": sampled,
        }
        self.mqtt_client.publish(f"{self.base_topic}/mission/path", json.dumps(payload), qos=0)

    def _publish_pose(self):
        if not self.mqtt_connected:
            return
        source = "odom"
        frame = "odom"
        x, y, yaw = self.odom_x, self.odom_y, self.odom_yaw

        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.02),
            )
            x = tf.transform.translation.x
            y = tf.transform.translation.y
            yaw = quaternion_to_yaw(tf.transform.rotation)
            frame = self.map_frame
            source = "tf"
            self.last_tf_wall_time = time.monotonic()
        except Exception:
            if self.last_tf_wall_time > 0.0 and (time.monotonic() - self.last_tf_wall_time) < 1.5:
                return
            if not self.has_odom:
                return

        self.pose_x, self.pose_y, self.pose_yaw = x, y, yaw
        self.has_pose = True

        payload = {
            "v": 1,
            "ts": self._now_ts(),
            "frame": frame,
            "x": round(x, 3),
            "y": round(y, 3),
            "yaw": round(yaw, 3),
            "vx": round(self.vx, 3),
            "wz": round(self.wz, 3),
            "source": source,
        }
        self.mqtt_client.publish(f"{self.base_topic}/telemetry/pose", json.dumps(payload), qos=0)

    def _publish_joints(self):
        if not self.mqtt_connected or not self.has_joints:
            return
        arm = getattr(self, "arm_joints", {"shoulder": 0.0, "elbow": 0.0, "wrist": 0.0, "cam_box_angle": 0.0})
        payload = {
            "v": 1,
            "ts": self._now_ts(),
            "arm": arm,
            "wheels": self.wheels,
        }
        self.mqtt_client.publish(f"{self.base_topic}/telemetry/joints", json.dumps(payload), qos=0)
    def _publish_sensors(self):
        if not self.mqtt_connected:
            return
        if self.ch4_ppm is None and self.battery_pct is None and self.battery_v is None:
            return
        payload = {
            "v": 1,
            "ts": self._now_ts(),
            "ch4_ppm": self.ch4_ppm if self.ch4_ppm is not None else 0.0,
            "battery_pct": self.battery_pct if self.battery_pct is not None else 0.0,
            "battery_v": self.battery_v if self.battery_v is not None else 0.0,
        }
        self.mqtt_client.publish(f"{self.base_topic}/telemetry/sensors", json.dumps(payload), qos=0)

    def shutdown_mqtt(self):
        self._publish_bridge_status(False)
        if self.mqtt_connected:
            offline_payload = json.dumps({"v": 1, "ts": self._now_ts(), "state": "offline"})
            self.mqtt_client.publish(
                f"{self.base_topic}/status", offline_payload, qos=1, retain=True
            )
        self.mqtt_client.loop_stop()
        self.mqtt_client.disconnect()


def main(args=None):
    rclpy.init(args=args)
    node = AMRTelemetryBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_mqtt()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()