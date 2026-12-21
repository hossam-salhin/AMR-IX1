#!/usr/bin/env python3
import json
import math
import os
import time
from datetime import datetime
from typing import Any, Dict, Optional

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, CompressedImage, Image
from std_msgs.msg import Bool, Float32, String
import tf2_ros


def quaternion_to_yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class AlertEngineNode(Node):
    """
    Hardware-agnostic ROS 2 alert rule engine for AMR-IX1.
    Evaluates:
      1. CH4 warning & critical (with hysteresis + debounce)
      2. Low battery warning & critical (with hysteresis + debounce)
      3. Per-station thermal hot-spot (sim-only when use_thermal:=true; saves evidence image)
      4. Localization lost (AMCL pose covariance threshold + debounce)
      5. Bridge / comms loss (MQTT link / telemetry watchdog)
    """

    def __init__(self):
        super().__init__("amr_alert_node")

        # General & topic parameters
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("gas_topic", "/gas/ch4")
        self.declare_parameter("battery_topic", "/battery_state")
        self.declare_parameter("amcl_pose_topic", "/amcl_pose")
        self.declare_parameter("mission_status_topic", "/mission/status")
        self.declare_parameter("thermal_topic", "/thermal/image")
        self.declare_parameter("rgb_topic", "/camera/image/compressed")
        self.declare_parameter("bridge_status_topic", "/bridge/mqtt_connected")
        self.declare_parameter("alerts_topic", "/events/alerts")
        self.declare_parameter("ack_topic", "/alerts/ack")
        self.declare_parameter("use_thermal", True)
        self.declare_parameter("evidence_dir", "~/inspection_runs/alert_evidence")
        self.declare_parameter("evidence_retention_days", 7.0)
        self.declare_parameter("evidence_max_mb", 200.0)

        # CH4 thresholds (ppm)
        self.declare_parameter("ch4_warn_on", 45.0)
        self.declare_parameter("ch4_warn_off", 38.0)
        self.declare_parameter("ch4_crit_on", 80.0)
        self.declare_parameter("ch4_crit_off", 70.0)
        self.declare_parameter("ch4_debounce_sec", 1.5)

        # Battery thresholds (%)
        self.declare_parameter("batt_warn_on", 25.0)
        self.declare_parameter("batt_warn_off", 28.0)
        self.declare_parameter("batt_crit_on", 15.0)
        self.declare_parameter("batt_crit_off", 18.0)
        self.declare_parameter("batt_debounce_sec", 2.0)

        # Thermal thresholds (Celsius, simulation-only)
        self.declare_parameter("thermal_warn_c", 55.0)
        self.declare_parameter("thermal_crit_c", 70.0)

        # Localization covariance thresholds
        self.declare_parameter("amcl_xy_cov_on", 0.50)
        self.declare_parameter("amcl_xy_cov_off", 0.25)
        self.declare_parameter("amcl_yaw_cov_on", 0.35)
        self.declare_parameter("amcl_yaw_cov_off", 0.15)
        self.declare_parameter("amcl_debounce_sec", 2.0)

        # Comms loss timeout
        self.declare_parameter("comms_loss_sec", 3.0)

        self.map_frame = str(self.get_parameter("map_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.use_thermal = bool(self.get_parameter("use_thermal").value)
        self.evidence_dir = os.path.expanduser(
            str(self.get_parameter("evidence_dir").value)
        )
        os.makedirs(self.evidence_dir, exist_ok=True)
        self.evidence_retention_days = max(0.0, float(self.get_parameter("evidence_retention_days").value))
        self.evidence_max_mb = max(0.0, float(self.get_parameter("evidence_max_mb").value))
        self._prune_evidence_dir()

        self.ch4_warn_on = float(self.get_parameter("ch4_warn_on").value)
        self.ch4_warn_off = float(self.get_parameter("ch4_warn_off").value)
        self.ch4_crit_on = float(self.get_parameter("ch4_crit_on").value)
        self.ch4_crit_off = float(self.get_parameter("ch4_crit_off").value)
        self.ch4_debounce = float(self.get_parameter("ch4_debounce_sec").value)

        self.batt_warn_on = float(self.get_parameter("batt_warn_on").value)
        self.batt_warn_off = float(self.get_parameter("batt_warn_off").value)
        self.batt_crit_on = float(self.get_parameter("batt_crit_on").value)
        self.batt_crit_off = float(self.get_parameter("batt_crit_off").value)
        self.batt_debounce = float(self.get_parameter("batt_debounce_sec").value)

        self.thermal_warn_c = float(self.get_parameter("thermal_warn_c").value)
        self.thermal_crit_c = float(self.get_parameter("thermal_crit_c").value)

        self.amcl_xy_on = float(self.get_parameter("amcl_xy_cov_on").value)
        self.amcl_xy_off = float(self.get_parameter("amcl_xy_cov_off").value)
        self.amcl_yaw_on = float(self.get_parameter("amcl_yaw_cov_on").value)
        self.amcl_yaw_off = float(self.get_parameter("amcl_yaw_cov_off").value)
        self.amcl_debounce = float(self.get_parameter("amcl_debounce_sec").value)

        self.comms_loss_sec = float(self.get_parameter("comms_loss_sec").value)

        # AI Gateway alert parameters (Phase 4)
        self.declare_parameter("ai_enabled", True)
        self.declare_parameter("ai_result_topic", "/ai/result")
        self.declare_parameter("ai_status_topic", "/ai/status")
        self.declare_parameter("ai_ppe_min_conf", 0.5)
        self.declare_parameter("ai_leak_min_conf", 0.5)
        self.declare_parameter("ai_patrol_trigger_count", 2)
        self.declare_parameter("ai_alert_cooldown_sec", 15.0)
        self.declare_parameter("ai_gauge_min_conf", 0.5)
        self.declare_parameter("ai_patrol_clear_count", 3)
        self.declare_parameter("ai_down_debounce_sec", 5.0)

        self.ai_enabled = bool(self.get_parameter("ai_enabled").value)
        ai_result_topic = str(self.get_parameter("ai_result_topic").value)
        ai_status_topic = str(self.get_parameter("ai_status_topic").value)
        self.ai_ppe_min_conf = float(self.get_parameter("ai_ppe_min_conf").value)
        self.ai_leak_min_conf = float(self.get_parameter("ai_leak_min_conf").value)
        self.ai_gauge_min_conf = float(self.get_parameter("ai_gauge_min_conf").value)
        self.ai_patrol_clear_count = max(1, int(self.get_parameter("ai_patrol_clear_count").value))
        self.ai_down_debounce_sec = max(0.0, float(self.get_parameter("ai_down_debounce_sec").value))

        self.ai_status_seen: bool = False
        self.ai_server_reachable: bool = False
        self.ai_server_status: str = "unknown"
        self.ai_patrol_trigger_count = max(1, int(self.get_parameter("ai_patrol_trigger_count").value))
        self.ai_alert_cooldown_sec = max(0.0, float(self.get_parameter("ai_alert_cooldown_sec").value))
        self.ai_ppe_hit_streak: int = 0
        self.ai_leak_hit_streak: int = 0
        self.ai_last_raised_mono: Dict[str, float] = {}
        self.ai_ppe_clean_streak: int = 0
        self.ai_leak_clean_streak: int = 0

        self.bridge = CvBridge()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Latest sensor & mission states
        self.ch4_ppm: Optional[float] = None
        self.battery_pct: Optional[float] = None
        self.xy_cov: Optional[float] = None
        self.yaw_cov: Optional[float] = None
        self.mission_state: str = "idle"
        self.current_station: str = ""
        self.latest_thermal_msg: Optional[Image] = None
        self.latest_rgb_msg: Optional[CompressedImage] = None
        self.evaluated_station_visit: Optional[str] = None

        self.bridge_connected: bool = True
        self.bridge_disconnected_since: Optional[float] = None

        # Debounce timers & active alert registry (keyed by rule type)
        self.pending_since: Dict[str, Optional[float]] = {
            "ch4_warning": None,
            "ch4_critical": None,
            "low_battery": None,
            "localization_lost": None,
            "ai_server_unreachable": None,
        }
        self.active_alerts: Dict[str, Dict[str, Any]] = {}

        qos_sensor = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        qos_reliable = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.alerts_pub = self.create_publisher(
            String, str(self.get_parameter("alerts_topic").value), qos_reliable
        )

        self.create_subscription(
            Float32, str(self.get_parameter("gas_topic").value), self._gas_cb, 10
        )
        self.create_subscription(
            BatteryState,
            str(self.get_parameter("battery_topic").value),
            self._battery_cb,
            10,
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            str(self.get_parameter("amcl_pose_topic").value),
            self._amcl_cb,
            qos_sensor,
        )
        self.create_subscription(
            String,
            str(self.get_parameter("mission_status_topic").value),
            self._mission_cb,
            10,
        )
        self.create_subscription(
            Bool,
            str(self.get_parameter("bridge_status_topic").value),
            self._bridge_status_cb,
            10,
        )
        self.create_subscription(
            String,
            str(self.get_parameter("ack_topic").value),
            self._ack_cb,
            qos_reliable,
        )
        self.create_subscription(
            CompressedImage,
            str(self.get_parameter("rgb_topic").value),
            self._rgb_cb,
            qos_sensor,
        )
        if self.use_thermal:
            self.create_subscription(
                Image,
                str(self.get_parameter("thermal_topic").value),
                self._thermal_cb,
                qos_sensor,
            )

        if self.ai_enabled:
            qos_ai_status = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.create_subscription(String, ai_result_topic, self._ai_result_cb, qos_reliable)
            self.create_subscription(String, ai_status_topic, self._ai_status_cb, qos_ai_status)

        self.create_timer(0.5, self._evaluate_rules)
        self.get_logger().info(
            f"AlertEngineNode started (use_thermal={self.use_thermal}, evidence_dir={self.evidence_dir})"
        )

    def _prune_evidence_dir(self) -> None:
        if not os.path.isdir(self.evidence_dir):
            return
        now = time.time()
        max_age_sec = self.evidence_retention_days * 86400.0 if self.evidence_retention_days > 0.0 else None
        max_bytes = int(self.evidence_max_mb * 1024 * 1024) if self.evidence_max_mb > 0.0 else None

        files = []
        for name in os.listdir(self.evidence_dir):
            fpath = os.path.join(self.evidence_dir, name)
            if not os.path.isfile(fpath):
                continue
            try:
                st = os.stat(fpath)
            except OSError:
                continue
            if max_age_sec is not None and (now - st.st_mtime) > max_age_sec:
                try:
                    os.remove(fpath)
                except OSError:
                    pass
                continue
            files.append((st.st_mtime, st.st_size, fpath))

        if max_bytes is not None:
            files.sort(key=lambda item: item[0])  # oldest first
            total = sum(item[1] for item in files)
            for _, size, fpath in files:
                if total <= max_bytes:
                    break
                try:
                    os.remove(fpath)
                    total -= size
                except OSError:
                    pass

    def _get_pose_dict(self) -> Dict[str, Any]:
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.02),
            )
            return {
                "frame": self.map_frame,
                "x": round(tf.transform.translation.x, 3),
                "y": round(tf.transform.translation.y, 3),
                "yaw": round(quaternion_to_yaw(tf.transform.rotation), 3),
            }
        except Exception:
            return {"frame": self.map_frame, "x": None, "y": None, "yaw": None}

    def _gas_cb(self, msg: Float32):
        self.ch4_ppm = float(msg.data)

    def _battery_cb(self, msg: BatteryState):
        pct = float(msg.percentage)
        self.battery_pct = pct * 100.0 if pct <= 1.0 else pct

    def _amcl_cb(self, msg: PoseWithCovarianceStamped):
        cov = msg.pose.covariance
        if len(cov) >= 36:
            self.xy_cov = float(cov[0]) + float(cov[7])
            self.yaw_cov = float(cov[35])

    def _rgb_cb(self, msg: CompressedImage):
        self.latest_rgb_msg = msg

    def _thermal_cb(self, msg: Image):
        self.latest_thermal_msg = msg

    def _ai_status_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        if not isinstance(data, dict):
            return
        self.ai_status_seen = True
        self.ai_server_reachable = bool(data.get("server_reachable", False))
        self.ai_server_status = str(data.get("server_status", "unknown"))

    def _ai_result_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        if not isinstance(data, dict):
            return

        kind = str(data.get("kind", "")).strip().lower()
        resp = data.get("response") if isinstance(data.get("response"), dict) else {}

        if kind == "patrol":
            if not data.get("ok"):
                return
            ev = resp.get("evidence") if isinstance(resp.get("evidence"), dict) else {}
            ev_path = str(ev.get("path", "")) if ev.get("saved") else ""

            ppe = resp.get("ppe") if isinstance(resp.get("ppe"), dict) else {}
            people = ppe.get("people") if isinstance(ppe.get("people"), list) else []
            violators = []
            for person in people:
                if not isinstance(person, dict):
                    continue
                conf = person.get("conf")
                if not isinstance(conf, (int, float)) or isinstance(conf, bool) or float(conf) < self.ai_ppe_min_conf:
                    continue
                if (person.get("helmet") is False or person.get("vest") is False) and person.get("compliant") is False:
                    violators.append(person)

            if violators:
                self.ai_ppe_clean_streak = 0
                self.ai_ppe_hit_streak += 1
                now_m = time.monotonic()
                in_cooldown = (
                    not bool(self.active_alerts.get("ppe_violation", {}).get("active", False))
                    and (now_m - self.ai_last_raised_mono.get("ppe_violation", -1e9)) < self.ai_alert_cooldown_sec
                )
                if self.ai_ppe_hit_streak >= self.ai_patrol_trigger_count and not in_cooldown:
                    self.ai_last_raised_mono["ppe_violation"] = now_m
                    self._raise_or_update(
                        rule_key="ppe_violation",
                        severity="warning",
                        value=float(len(violators)),
                        threshold=1.0,
                        unit="person",
                        message=f"PPE violation detected: {len(violators)} non-compliant person(s)",
                        evidence_path=ev_path,
                    )
            else:
                self.ai_ppe_hit_streak = 0
                self.ai_ppe_clean_streak += 1
                if self.ai_ppe_clean_streak >= self.ai_patrol_clear_count:
                    self._clear_rule("ppe_violation")

            leak = resp.get("leak") if isinstance(resp.get("leak"), dict) else {}
            regions = leak.get("regions") if isinstance(leak.get("regions"), list) else []
            valid_regions = [
                r for r in regions
                if isinstance(r, dict)
                and isinstance(r.get("conf"), (int, float))
                and not isinstance(r.get("conf"), bool)
                and float(r["conf"]) >= self.ai_leak_min_conf
            ]
            if leak.get("detected") and valid_regions:
                self.ai_leak_clean_streak = 0
                self.ai_leak_hit_streak += 1
                now_m = time.monotonic()
                in_cooldown = (
                    not bool(self.active_alerts.get("leak_detected", {}).get("active", False))
                    and (now_m - self.ai_last_raised_mono.get("leak_detected", -1e9)) < self.ai_alert_cooldown_sec
                )
                if self.ai_leak_hit_streak >= self.ai_patrol_trigger_count and not in_cooldown:
                    self.ai_last_raised_mono["leak_detected"] = now_m
                    max_conf = max(float(r["conf"]) for r in valid_regions)
                    types_str = ", ".join(sorted({str(r.get("type", "unknown")) for r in valid_regions}))
                    self._raise_or_update(
                        rule_key="leak_detected",
                        severity="critical",
                        value=max_conf,
                        threshold=self.ai_leak_min_conf,
                        unit="conf",
                        message=f"Leak detected ({types_str}): {len(valid_regions)} region(s), max conf {max_conf:.2f}",
                        evidence_path=ev_path,
                    )
            else:
                self.ai_leak_hit_streak = 0
                self.ai_leak_clean_streak += 1
                if self.ai_leak_clean_streak >= self.ai_patrol_clear_count:
                    self._clear_rule("leak_detected")
            return

        if kind == "gauge":
            station = str(data.get("station", "")).strip()
            rule_key = f"gauge_read_failed_{station}" if station else "gauge_read_failed"
            ok = bool(data.get("ok", False))
            ai_status = str(data.get("ai_status", "error")).strip().lower()
            conf_raw = resp.get("confidence")
            conf = float(conf_raw) if isinstance(conf_raw, (int, float)) and not isinstance(conf_raw, bool) else 0.0
            quality = str(resp.get("image_quality", "")).strip()
            err_code = str(data.get("error_code", "")).strip()

            if ok and ai_status == "ok" and conf >= self.ai_gauge_min_conf:
                self._clear_rule(rule_key)
                return

            if ok and ai_status == "ok":
                reason = f"low_confidence (conf={conf:.2f})"
            elif err_code:
                reason = f"{ai_status} ({err_code})"
            else:
                reason = ai_status
            if quality and quality != "ok":
                reason += f", quality={quality}"
            label = station or "unknown"
            self._raise_or_update(
                rule_key=rule_key,
                severity="warning",
                value=conf,
                threshold=self.ai_gauge_min_conf,
                unit="conf",
                message=f"Gauge read failed at {label}: {reason}",
                station=station,
                per_event=True,
            )

    def _bridge_status_cb(self, msg: Bool):
        now = time.time()
        connected = bool(msg.data)
        if not connected and self.bridge_connected:
            self.bridge_disconnected_since = now
        elif connected and not self.bridge_connected:
            self.bridge_disconnected_since = None
            # Republish any unacknowledged active alerts upon reconnect
            for alert in self.active_alerts.values():
                if alert.get("active") and not alert.get("ack"):
                    alert["ts"] = now
                    self._publish_alert(alert)
        self.bridge_connected = connected

    def _mission_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        state = str(data.get("state", "idle")).lower()
        station = str(data.get("station", ""))
        self.mission_state = state
        self.current_station = station

        if state == "inspecting" and station:
            visit_key = f"{station}_{data.get('index', 0)}"
            if self.evaluated_station_visit != visit_key:
                self.evaluated_station_visit = visit_key
                self._evaluate_station_thermal(station)
        elif state != "inspecting":
            self.evaluated_station_visit = None

    def _ack_cb(self, msg: String):
        try:
            payload = json.loads(msg.data)
            target_id = str(payload.get("id", "")).strip()
        except Exception:
            target_id = msg.data.strip()

        if not target_id:
            return

        now = time.time()
        for alert in list(self.active_alerts.values()):
            if target_id in ("all", alert["id"]) and not alert["ack"]:
                alert["ack"] = True
                alert["ack_ts"] = now
                alert["ts"] = now
                self._publish_alert(alert)
                self.get_logger().info(f"Alert acknowledged: {alert['id']}")

    def _publish_alert(self, alert: Dict[str, Any]):
        out = String()
        out.data = json.dumps(alert)
        self.alerts_pub.publish(out)

    def _raise_or_update(
        self,
        rule_key: str,
        severity: str,
        value: float,
        threshold: float,
        unit: str,
        message: str,
        station: str = "",
        evidence_path: str = "",
        per_event: bool = False,
    ):
        now = time.time()
        existing = self.active_alerts.get(rule_key)
        if existing and existing.get("active") and not per_event:
            existing["ts"] = now
            existing["value"] = round(value, 2)
            if existing.get("severity") != severity:
                existing["severity"] = severity
                existing["threshold"] = threshold
                existing["message"] = message
                existing["ack"] = False
                existing["ack_ts"] = None
                self._publish_alert(existing)
            return

        alert_id = f"{rule_key}_{int(now * 1000)}"
        alert = {
            "v": 1,
            "ts": now,
            "id": alert_id,
            "type": rule_key,
            "severity": severity,
            "active": True,
            "ts_raised": now,
            "pose": self._get_pose_dict(),
            "station": station or self.current_station,
            "value": round(value, 2),
            "threshold": threshold,
            "unit": unit,
            "evidence_image_path": evidence_path,
            "ack": False,
            "ack_ts": None,
            "message": message,
        }
        self.active_alerts[rule_key] = alert
        self._publish_alert(alert)
        self.get_logger().warning(f"ALERT RAISED [{severity.upper()}] {alert_id}: {message}")

    def _clear_rule(self, rule_key: str):
        existing = self.active_alerts.get(rule_key)
        if existing and existing.get("active"):
            now = time.time()
            existing["active"] = False
            existing["ts"] = now
            self._publish_alert(existing)
            self.get_logger().info(f"ALERT CLEARED: {existing['id']}")

    def _evaluate_debounced(
        self,
        rule_key: str,
        cond_on: bool,
        cond_off: bool,
        debounce_sec: float,
        severity: str,
        value: float,
        threshold: float,
        unit: str,
        message: str,
    ):
        now = time.monotonic()
        active = bool(self.active_alerts.get(rule_key, {}).get("active", False))

        if not active:
            if cond_on:
                if self.pending_since[rule_key] is None:
                    self.pending_since[rule_key] = now
                elif (now - self.pending_since[rule_key]) >= debounce_sec:
                    self.pending_since[rule_key] = None
                    self._raise_or_update(
                        rule_key, severity, value, threshold, unit, message
                    )
            else:
                self.pending_since[rule_key] = None
        else:
            if cond_off:
                self.pending_since[rule_key] = None
                self._clear_rule(rule_key)

    def _evaluate_station_thermal(self, station: str):
        if not self.use_thermal or self.latest_thermal_msg is None:
            return

        try:
            thermal_raw = self.bridge.imgmsg_to_cv2(
                self.latest_thermal_msg, desired_encoding="mono8"
            )
            # Ignition Fortress thermal encoding: T_C = pixel * 3.0 - 273.15
            temp_c = thermal_raw.astype(np.float32) * 3.0 - 273.15
            max_temp_c = float(np.max(temp_c))
        except Exception as exc:
            self.get_logger().error(f"Thermal hotspot evaluation failed: {exc}")
            return

        if max_temp_c < self.thermal_warn_c:
            return

        severity = "critical" if max_temp_c >= self.thermal_crit_c else "warning"
        threshold = (
            self.thermal_crit_c if severity == "critical" else self.thermal_warn_c
        )

        stamp_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        evidence_path = os.path.join(
            self.evidence_dir, f"{station}_{stamp_str}_thermal.png"
        )
        try:
            cv2.imwrite(evidence_path, thermal_raw)
            self._prune_evidence_dir()
        except Exception as exc:
            self.get_logger().warning(f"Failed saving thermal evidence image: {exc}")
            evidence_path = ""

        self._raise_or_update(
            rule_key=f"thermal_hotspot_{station}",
            severity=severity,
            value=max_temp_c,
            threshold=threshold,
            unit="C",
            message=f"Thermal hotspot at {station}: {max_temp_c:.1f} C (threshold {threshold:.1f} C)",
            station=station,
            evidence_path=evidence_path,
            per_event=True,
        )

    def _evaluate_rules(self):
        # 1. CH4 Critical & Warning (mutually tiered with hysteresis + debounce)
        if self.ch4_ppm is not None:
            ppm = self.ch4_ppm
            self._evaluate_debounced(
                rule_key="ch4_critical",
                cond_on=ppm >= self.ch4_crit_on,
                cond_off=ppm <= self.ch4_crit_off,
                debounce_sec=self.ch4_debounce,
                severity="critical",
                value=ppm,
                threshold=self.ch4_crit_on,
                unit="ppm",
                message=f"CH4 critical concentration: {ppm:.1f} ppm (>= {self.ch4_crit_on:.0f} ppm)",
            )
            crit_active = bool(
                self.active_alerts.get("ch4_critical", {}).get("active", False)
            )
            if crit_active:
                self._clear_rule("ch4_warning")
            else:
                self._evaluate_debounced(
                    rule_key="ch4_warning",
                    cond_on=ppm >= self.ch4_warn_on,
                    cond_off=ppm <= self.ch4_warn_off,
                    debounce_sec=self.ch4_debounce,
                    severity="warning",
                    value=ppm,
                    threshold=self.ch4_warn_on,
                    unit="ppm",
                    message=f"Elevated CH4 concentration: {ppm:.1f} ppm (>= {self.ch4_warn_on:.0f} ppm)",
                )

        # 2. Low Battery (warning < 25%, critical < 15%)
        if self.battery_pct is not None:
            pct = self.battery_pct
            sev = "critical" if pct <= self.batt_crit_on else "warning"
            thresh = self.batt_crit_on if sev == "critical" else self.batt_warn_on
            self._evaluate_debounced(
                rule_key="low_battery",
                cond_on=pct <= self.batt_warn_on,
                cond_off=pct >= self.batt_warn_off,
                debounce_sec=self.batt_debounce,
                severity=sev,
                value=pct,
                threshold=thresh,
                unit="%",
                message=f"Low battery ({sev}): {pct:.1f}% (<= {thresh:.0f}%)",
            )

        # 3. Localization Lost (AMCL covariance)
        if self.xy_cov is not None and self.yaw_cov is not None:
            loc_bad = (self.xy_cov >= self.amcl_xy_on) or (
                self.yaw_cov >= self.amcl_yaw_on
            )
            loc_ok = (self.xy_cov <= self.amcl_xy_off) and (
                self.yaw_cov <= self.amcl_yaw_off
            )
            self._evaluate_debounced(
                rule_key="localization_lost",
                cond_on=loc_bad,
                cond_off=loc_ok,
                debounce_sec=self.amcl_debounce,
                severity="critical",
                value=self.xy_cov,
                threshold=self.amcl_xy_on,
                unit="m^2",
                message=f"Localization uncertainty high (xy_cov={self.xy_cov:.2f} m^2, yaw_cov={self.yaw_cov:.2f} rad^2)",
            )

        # 4. Bridge / Comms Loss
        if not self.bridge_connected and self.bridge_disconnected_since is not None:
            elapsed = time.time() - self.bridge_disconnected_since
            if elapsed >= self.comms_loss_sec:
                self._raise_or_update(
                    rule_key="comms_loss",
                    severity="critical",
                    value=elapsed,
                    threshold=self.comms_loss_sec,
                    unit="s",
                    message=f"MQTT telemetry bridge link lost for {elapsed:.1f} s",
                )
        elif self.bridge_connected:
            self._clear_rule("comms_loss")

        # 5. AI Server Unreachable / Unhealthy
        if self.ai_enabled and self.ai_status_seen and self.ai_server_status != "unknown":
            ai_bad = (not self.ai_server_reachable) or (self.ai_server_status != "ok")
            ai_ok = self.ai_server_reachable and (self.ai_server_status == "ok")
            msg = (
                "AI server unreachable"
                if not self.ai_server_reachable
                else f"AI server unhealthy: {self.ai_server_status}"
            )
            self._evaluate_debounced(
                rule_key="ai_server_unreachable",
                cond_on=ai_bad,
                cond_off=ai_ok,
                debounce_sec=self.ai_down_debounce_sec,
                severity="warning",
                value=0.0 if not self.ai_server_reachable else 1.0,
                threshold=1.0,
                unit="state",
                message=msg,
            )


def main(args=None):
    rclpy.init(args=args)
    node = AlertEngineNode()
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