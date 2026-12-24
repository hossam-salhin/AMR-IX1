#!/usr/bin/env python3
"""AMR-IX1 Vision Gateway: single-pass JPEG relay + AI Services HTTP Contract v1 client."""

import json
import os
from pathlib import Path
import queue
import threading
import time
import uuid
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np
import requests
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import String

from amr_ix1_vision.gauge_registry import check_reading_sanity, load_and_validate_registry

VALID_GAUGE_STATUSES = {"ok", "low_confidence", "not_found", "bad_image"}
PATROL_COMMANDS = {"patrol", "patrol_scan"}
GAUGE_COMMANDS = {"gauge", "read_gauge", "capture", "inspect", "high_fps_inspect"}
IDLE_COMMANDS = {"idle", "stop", "stow", "pause", "standby"}
RETRYABLE_ERROR_CODES = {"TIMEOUT", "CONNECTION_ERROR", "HTTP_5XX", "INVALID_JSON", "INVALID_SCHEMA"}


def _is_number(val: Any) -> bool:
    return isinstance(val, (int, float)) and not isinstance(val, bool)


def validate_patrol_response(expected_req_id: str, data: Any) -> Tuple[bool, str]:
    if not isinstance(data, dict):
        return False, "INVALID_SCHEMA"
    if "error" in data and isinstance(data["error"], dict):
        return False, str(data["error"].get("code", "SERVER_ERROR"))
    if str(data.get("request_id", "")) != expected_req_id:
        return False, "REQUEST_ID_MISMATCH"
    ppe = data.get("ppe")
    leak = data.get("leak")
    if not isinstance(ppe, dict) or not isinstance(ppe.get("people"), list) or not isinstance(ppe.get("violation"), bool):
        return False, "INVALID_SCHEMA"
    if not isinstance(leak, dict) or not isinstance(leak.get("detected"), bool) or not isinstance(leak.get("regions"), list):
        return False, "INVALID_SCHEMA"
    if not isinstance(data.get("model_versions"), dict) or not _is_number(data.get("inference_ms")):
        return False, "INVALID_SCHEMA"
    return True, "ok"


def validate_gauge_response(expected_req_id: str, data: Any) -> Tuple[bool, str]:
    if not isinstance(data, dict):
        return False, "INVALID_SCHEMA"
    if "error" in data and isinstance(data["error"], dict):
        return False, str(data["error"].get("code", "SERVER_ERROR"))
    if str(data.get("request_id", "")) != expected_req_id:
        return False, "REQUEST_ID_MISMATCH"
    status = data.get("status")
    if status not in VALID_GAUGE_STATUSES:
        return False, "INVALID_SCHEMA"
    if status == "ok" and not _is_number(data.get("value")):
        return False, "INVALID_SCHEMA"
    conf = data.get("confidence")
    if not _is_number(conf) or not (0.0 <= float(conf) <= 1.0):
        return False, "INVALID_SCHEMA"
    if not isinstance(data.get("model_versions"), dict) or not _is_number(data.get("inference_ms")):
        return False, "INVALID_SCHEMA"
    return True, str(status)


def _extract_error_code(resp: requests.Response) -> Tuple[str, str]:
    code = f"HTTP_{resp.status_code}"
    msg = resp.reason or ""
    try:
        body = resp.json()
        if isinstance(body, dict) and isinstance(body.get("error"), dict):
            code = str(body["error"].get("code") or code)
            msg = str(body["error"].get("message") or msg)
    except ValueError:
        pass
    if resp.status_code >= 500 and code.startswith("HTTP_"):
        code = "HTTP_5XX"
    return code, msg


class VisionGatewayNode(Node):
    """Subscribes to RGB camera once, republishes JPEG CompressedImage, and calls AI Contract v1."""

    def __init__(self) -> None:
        super().__init__("vision_gateway")

        self.declare_parameter("robot_id", "ix1")
        self.declare_parameter("ai_base_url", "http://127.0.0.1:8000")
        self.declare_parameter("api_key_env", "AI_API_KEY")
        self.declare_parameter("mission_id", "m-local")

        self.declare_parameter("camera_topic", "/camera/image")
        self.declare_parameter("compressed_topic", "/camera/image/compressed")
        self.declare_parameter("use_compressed_input", True)
        self.declare_parameter("enable_compressed_relay", False)
        self.declare_parameter("compressed_jpeg_quality", 75)

        self.declare_parameter("initial_mode", "idle")
        self.declare_parameter("max_frame_age_sec", 1.5)

        self.declare_parameter("patrol_interval_sec", 1.0)
        self.declare_parameter("patrol_width", 640)
        self.declare_parameter("patrol_height", 480)
        self.declare_parameter("patrol_jpeg_quality", 80)
        self.declare_parameter("patrol_timeout_sec", 3.0)

        self.declare_parameter("gauge_burst_count", 3)
        self.declare_parameter("gauge_burst_spacing_sec", 0.25)
        self.declare_parameter("gauge_frame_wait_sec", 2.0)
        self.declare_parameter("gauge_jpeg_quality", 90)
        self.declare_parameter("gauge_timeout_sec", 8.0)
        self.declare_parameter("gauge_max_retries", 2)
        self.declare_parameter("retry_backoff_sec", 0.5)

        self.declare_parameter("health_interval_sec", 10.0)
        self.declare_parameter("health_timeout_sec", 2.0)

        self.declare_parameter("default_gauge_id", "PG-DEFAULT")
        self.declare_parameter("default_gauge_type", "analog_dial")
        self.declare_parameter("default_gauge_min_angle_deg", -135.0)
        self.declare_parameter("default_gauge_max_angle_deg", 135.0)
        self.declare_parameter("default_gauge_min_value", 0.0)
        self.declare_parameter("default_gauge_max_value", 10.0)
        self.declare_parameter("default_gauge_unit", "bar")
        self.declare_parameter("gauge_registry_file", "gauge_registry.yaml")
        self.declare_parameter("waypoints_file", "inspection_waypoints_cell_centers.yaml")

        self.robot_id = str(self.get_parameter("robot_id").value).strip()
        self.ai_base_url = str(self.get_parameter("ai_base_url").value).strip().rstrip("/")
        self.api_key_env = str(self.get_parameter("api_key_env").value).strip()
        self.api_key = os.getenv(self.api_key_env, "").strip()
        self.mission_id = str(self.get_parameter("mission_id").value).strip()

        self.camera_topic = str(self.get_parameter("camera_topic").value).strip()
        self.compressed_topic = str(self.get_parameter("compressed_topic").value).strip()
        self.use_compressed_input = bool(self.get_parameter("use_compressed_input").value)
        self.enable_compressed_relay = bool(self.get_parameter("enable_compressed_relay").value)
        self._latest_jpeg: Optional[bytes] = None
        self.compressed_jpeg_quality = int(np.clip(self.get_parameter("compressed_jpeg_quality").value, 10, 100))

        init_mode = str(self.get_parameter("initial_mode").value).strip().lower()
        self._mode = init_mode if init_mode in ("idle", "patrol") else "idle"
        self.max_frame_age_sec = max(0.1, float(self.get_parameter("max_frame_age_sec").value))

        self.patrol_interval_sec = max(0.2, float(self.get_parameter("patrol_interval_sec").value))
        self.patrol_width = max(64, int(self.get_parameter("patrol_width").value))
        self.patrol_height = max(64, int(self.get_parameter("patrol_height").value))
        self.patrol_jpeg_quality = int(np.clip(self.get_parameter("patrol_jpeg_quality").value, 10, 100))
        self.patrol_timeout_sec = max(0.5, float(self.get_parameter("patrol_timeout_sec").value))

        self.gauge_burst_count = int(np.clip(self.get_parameter("gauge_burst_count").value, 1, 5))
        self.gauge_burst_spacing_sec = max(0.0, float(self.get_parameter("gauge_burst_spacing_sec").value))
        self.gauge_frame_wait_sec = max(0.2, float(self.get_parameter("gauge_frame_wait_sec").value))
        self.gauge_jpeg_quality = int(np.clip(self.get_parameter("gauge_jpeg_quality").value, 10, 100))
        self.gauge_timeout_sec = max(0.5, float(self.get_parameter("gauge_timeout_sec").value))
        self.gauge_max_retries = max(0, int(self.get_parameter("gauge_max_retries").value))
        self.retry_backoff_sec = max(0.0, float(self.get_parameter("retry_backoff_sec").value))

        self.health_interval_sec = max(1.0, float(self.get_parameter("health_interval_sec").value))
        self.health_timeout_sec = max(0.5, float(self.get_parameter("health_timeout_sec").value))

        reg_file_param = str(self.get_parameter("gauge_registry_file").value).strip()
        wp_file_param = str(self.get_parameter("waypoints_file").value).strip()
        self.gauge_registry: Dict[str, Dict[str, Any]] = {}
        self._last_gauge_values: Dict[str, float] = {}
        if reg_file_param:
            reg_path = Path(reg_file_param)
            if not reg_path.is_absolute():
                reg_path = Path(get_package_share_directory("amr_ix1_vision")) / "config" / reg_file_param
            wp_path = None
            if wp_file_param:
                cand = Path(wp_file_param)
                if not cand.is_absolute():
                    try:
                        cand = Path(get_package_share_directory("amr_ix1_mission")) / "config" / wp_file_param
                    except Exception:
                        cand = None
                if cand is not None and cand.is_file():
                    wp_path = str(cand)
            self.gauge_registry = load_and_validate_registry(str(reg_path), wp_path)
            self.get_logger().info(
                f"Loaded gauge registry ({len(self.gauge_registry)} stations): {sorted(self.gauge_registry.keys())}"
            )

        self.default_gauge = {
            "gauge_id": str(self.get_parameter("default_gauge_id").value),
            "type": str(self.get_parameter("default_gauge_type").value),
            "min_angle_deg": float(self.get_parameter("default_gauge_min_angle_deg").value),
            "max_angle_deg": float(self.get_parameter("default_gauge_max_angle_deg").value),
            "min_value": float(self.get_parameter("default_gauge_min_value").value),
            "max_value": float(self.get_parameter("default_gauge_max_value").value),
            "unit": str(self.get_parameter("default_gauge_unit").value),
        }

        self.bridge = CvBridge()
        self._frame_cond = threading.Condition()
        self._latest_bgr: Optional[np.ndarray] = None
        self._latest_mono: float = 0.0
        self._frame_seq: int = 0
        self._camera_res: List[int] = [0, 0]
        self._warned_low_res: bool = False

        self._state_lock = threading.Lock()
        self._in_flight: bool = False
        self._server_reachable: bool = False
        self._server_status: str = "unknown"
        self._models: Dict[str, Any] = {}
        self._last_error: str = ""
        self._last_inference_ms: Optional[int] = None
        self._consecutive_failures: int = 0

        self._cmd_queue: "queue.Queue[Dict[str, Any]]" = queue.Queue(maxsize=8)
        self._stop_event = threading.Event()
        self._health_wakeup = threading.Event()
        self._session = requests.Session()

        cam_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        reliable_one = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        status_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.compressed_pub = None
        if self.enable_compressed_relay and not self.use_compressed_input:
            self.compressed_pub = self.create_publisher(CompressedImage, self.compressed_topic, reliable_one)

        self.result_pub = self.create_publisher(String, "/ai/result", 10)
        self.status_pub = self.create_publisher(String, "/ai/status", status_qos)
        self.ack_pub = self.create_publisher(String, "/ai/inspect_ack", 10)

        if self.use_compressed_input:
            self.create_subscription(CompressedImage, self.compressed_topic, self._compressed_cb, cam_qos)
        else:
            self.create_subscription(Image, self.camera_topic, self._image_cb, cam_qos)
        self.create_subscription(String, "/ai/inspect_cmd", self._inspect_cmd_cb, 10)

        self._worker_thread = threading.Thread(target=self._worker_loop, name="vision_ai_worker", daemon=True)
        self._health_thread = threading.Thread(target=self._health_loop, name="vision_ai_health", daemon=True)
        self._worker_thread.start()
        self._health_thread.start()

        self._publish_status()
        key_state = f"set (${self.api_key_env})" if self.api_key else f"empty (${self.api_key_env})"
        self.get_logger().info(
            f"VisionGateway started: camera={self.camera_topic} -> relay={self.compressed_topic} "
            f"(enabled={self.enable_compressed_relay}), ai_url={self.ai_base_url}, "
            f"mode={self._mode}, api_key={key_state}"
        )

    def _auth_headers(self) -> Dict[str, str]:
        return {"X-API-Key": self.api_key} if self.api_key else {}

    def _image_cb(self, msg: Image) -> None:
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warning(f"cv_bridge conversion failed: {exc}")
            return

        h, w = bgr.shape[:2]
        if not self._warned_low_res and (w < 1280 or h < 720):
            self._warned_low_res = True
            self.get_logger().warning(
                f"Camera resolution is {w}x{h} (< 1280x720 recommended for analog gauge reading)."
            )

        with self._frame_cond:
            self._latest_bgr = bgr
            self._latest_mono = time.monotonic()
            self._frame_seq += 1
            self._camera_res = [int(w), int(h)]
            self._frame_cond.notify_all()

        if self.compressed_pub is not None:
            ok, encoded = cv2.imencode(
                ".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), self.compressed_jpeg_quality]
            )
            if ok:
                out = CompressedImage()
                out.header = msg.header
                out.format = "jpeg"
                out.data = encoded.tobytes()
                self.compressed_pub.publish(out)

    def _compressed_cb(self, msg: CompressedImage) -> None:
        raw = bytes(msg.data)
        if not raw:
            return
        with self._frame_cond:
            self._latest_jpeg = raw
            self._latest_bgr = None
            self._latest_mono = time.monotonic()
            self._frame_seq += 1
            self._frame_cond.notify_all()

    def _inspect_cmd_cb(self, msg: String) -> None:
        raw = msg.data.strip()
        if not raw:
            return
        try:
            payload = json.loads(raw)
            if not isinstance(payload, dict):
                payload = {"command": raw}
        except ValueError:
            payload = {"command": raw}

        cmd = str(payload.get("command", payload.get("mode", ""))).strip().lower()
        if not cmd:
            return

        if cmd in PATROL_COMMANDS:
            with self._state_lock:
                self._mode = "patrol"
            self.get_logger().info("Switched vision_gateway mode -> patrol")
            self._publish_status()
            return

        if cmd in IDLE_COMMANDS:
            with self._state_lock:
                self._mode = "idle"
            self.get_logger().info("Switched vision_gateway mode -> idle")
            self._publish_status()
            return

        if cmd == "health":
            self._health_wakeup.set()
            return

        if cmd in GAUGE_COMMANDS:
            try:
                self._cmd_queue.put_nowait(payload)
                self.get_logger().info(
                    f"Queued gauge job: station={payload.get('station', '')!r}, command={cmd}"
                )
            except queue.Full:
                self.get_logger().warning("Gauge command queue full; dropping request.")
            return

        self.get_logger().warning(f"Ignoring unknown /ai/inspect_cmd command: {cmd!r}")

    def _publish_status(self) -> None:
        with self._frame_cond:
            cam_age = (time.monotonic() - self._latest_mono) if self._latest_mono > 0.0 else float("inf")
            cam_res = list(self._camera_res)
        with self._state_lock:
            doc = {
                "v": 1,
                "ts": round(time.time(), 3),
                "gateway_mode": self._mode,
                "server_reachable": self._server_reachable,
                "server_status": self._server_status,
                "models": self._models,
                "last_error": self._last_error,
                "last_inference_ms": self._last_inference_ms,
                "consecutive_failures": self._consecutive_failures,
                "camera_active": cam_age <= self.max_frame_age_sec,
                "camera_resolution": cam_res,
                "in_flight": self._in_flight,
            }
        msg = String()
        msg.data = json.dumps(doc)
        self.status_pub.publish(msg)

    def _publish_result(self, doc: Dict[str, Any]) -> None:
        msg = String()
        msg.data = json.dumps(doc)
        self.result_pub.publish(msg)

    def _publish_ack(
        self,
        station: str,
        ai_status: str,
        req_id: str,
        value: Any = None,
        unit: str = "",
        confidence: Optional[float] = None,
        error_code: str = "",
    ) -> None:
        # "status": "done" satisfies inspection_mission.py's existing ack check immediately
        # while "ai_status" preserves the real outcome (ok, low_confidence, not_found, error, etc.).
        ack = {
            "status": "done",
            "ai_status": ai_status,
            "station": station,
            "request_id": req_id,
            "value": value,
            "unit": unit,
            "confidence": confidence,
            "error_code": error_code,
            "ts": round(time.time(), 3),
        }
        msg = String()
        msg.data = json.dumps(ack)
        self.ack_pub.publish(msg)

    def _record_success(self, inference_ms: Optional[int]) -> None:
        with self._state_lock:
            self._consecutive_failures = 0
            self._last_error = ""
            if inference_ms is not None:
                self._last_inference_ms = int(inference_ms)
        self._publish_status()

    def _record_failure(self, err_code: str) -> None:
        with self._state_lock:
            self._consecutive_failures += 1
            self._last_error = err_code
        self._publish_status()

    def _get_fresh_frame_copy(self, min_seq: int = 0, wait_sec: float = 0.0) -> Tuple[Optional[np.ndarray], int, List[int]]:
        deadline = time.monotonic() + wait_sec
        with self._frame_cond:
            while not self._stop_event.is_set():
                age = (time.monotonic() - self._latest_mono) if self._latest_mono > 0.0 else float("inf")
                if self._latest_bgr is not None and self._frame_seq > min_seq and age <= self.max_frame_age_sec:
                    return self._latest_bgr.copy(), self._frame_seq, list(self._camera_res)
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return None, self._frame_seq, list(self._camera_res)
                self._frame_cond.wait(timeout=min(remaining, 0.2))
        return None, self._frame_seq, list(self._camera_res)

    def _encode_jpeg(self, bgr: np.ndarray, quality: int, max_size: Optional[Tuple[int, int]] = None) -> Optional[bytes]:
        img = bgr
        if max_size is not None:
            tw, th = max_size
            h, w = img.shape[:2]
            if w > tw or h > th:
                img = cv2.resize(img, (tw, th), interpolation=cv2.INTER_AREA)
        ok, enc = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
        return enc.tobytes() if ok else None

    def _run_patrol_once(self) -> None:
        jpeg = None
        res = list(self._camera_res)
        if self.use_compressed_input:
            with self._frame_cond:
                if self._latest_jpeg is not None and (time.monotonic() - self._latest_mono) <= self.max_frame_age_sec:
                    jpeg = self._latest_jpeg
        else:
            frame, _, res = self._get_fresh_frame_copy(min_seq=0, wait_sec=0.0)
            if frame is None:
                return
            jpeg = self._encode_jpeg(frame, self.patrol_jpeg_quality, (self.patrol_width, self.patrol_height))
            if jpeg is None:
                self._record_failure("ENCODE_ERROR")
                return
        if jpeg is None:
            return

        req_id = f"p-{uuid.uuid4().hex[:12]}"
        meta = {
            "request_id": req_id,
            "robot_id": self.robot_id,
            "ts": round(time.time(), 3),
            "mission_id": self.mission_id,
            "station": None,
            "mode": "patrol",
        }

        with self._state_lock:
            self._in_flight = True
        try:
            t0 = time.monotonic()
            resp = self._session.post(
                f"{self.ai_base_url}/v1/analyze/patrol",
                headers=self._auth_headers(),
                data={"meta": json.dumps(meta)},
                files={"image": ("patrol.jpg", jpeg, "image/jpeg")},
                timeout=self.patrol_timeout_sec,
            )
            rtt_ms = int((time.monotonic() - t0) * 1000)

            if resp.status_code != 200:
                code, emsg = _extract_error_code(resp)
                self.get_logger().warning(f"Patrol call failed ({resp.status_code} {code}): {emsg}")
                self._record_failure(code)
                self._publish_result({
                    "v": 1, "ts": round(time.time(), 3), "kind": "patrol",
                    "request_id": req_id, "ok": False, "error_code": code,
                    "http_status": resp.status_code, "rtt_ms": rtt_ms,
                })
                return

            try:
                body = resp.json()
            except ValueError:
                self.get_logger().warning(f"Patrol returned invalid JSON (req={req_id}).")
                self._record_failure("INVALID_JSON")
                self._publish_result({
                    "v": 1, "ts": round(time.time(), 3), "kind": "patrol",
                    "request_id": req_id, "ok": False, "error_code": "INVALID_JSON", "rtt_ms": rtt_ms,
                })
                return

            valid, reason = validate_patrol_response(req_id, body)
            if not valid:
                self.get_logger().warning(f"Patrol response failed validation: {reason} (req={req_id})")
                self._record_failure(reason)
                self._publish_result({
                    "v": 1, "ts": round(time.time(), 3), "kind": "patrol",
                    "request_id": req_id, "ok": False, "error_code": reason, "rtt_ms": rtt_ms,
                })
                return

            # Save robot-side evidence JPEG on PPE/leak violations if server did not
            ppe_hit = isinstance(body.get("ppe"), dict) and bool(body["ppe"].get("violation"))
            leak_dict = body.get("leak") if isinstance(body.get("leak"), dict) else {}
            leak_hit = bool(leak_dict.get("detected")) and bool(leak_dict.get("regions"))
            ev_existing = body.get("evidence") if isinstance(body.get("evidence"), dict) else {}
            if (ppe_hit or leak_hit) and not ev_existing.get("saved"):
                try:
                    ev_dir = os.path.expanduser("~/inspection_runs/alert_evidence")
                    os.makedirs(ev_dir, exist_ok=True)
                    ev_path = os.path.join(ev_dir, f"patrol_{req_id}.jpg")
                    with open(ev_path, "wb") as f:
                        f.write(jpeg)
                    body["evidence"] = {"saved": True, "path": ev_path, "source": "vision_gateway"}
                except OSError as exc:
                    self.get_logger().warning(f"Failed to save patrol evidence JPEG: {exc}")

            self._record_success(body.get("inference_ms"))
            self._publish_result({
                "v": 1, "ts": round(time.time(), 3), "kind": "patrol",
                "request_id": req_id, "ok": True, "rtt_ms": rtt_ms,
                "camera_resolution": res, "response": body,
            })
        except requests.exceptions.Timeout:
            self.get_logger().warning(f"Patrol request timed out after {self.patrol_timeout_sec:.1f}s (req={req_id}).")
            self._record_failure("TIMEOUT")
            self._publish_result({
                "v": 1, "ts": round(time.time(), 3), "kind": "patrol",
                "request_id": req_id, "ok": False, "error_code": "TIMEOUT",
            })
        except requests.exceptions.RequestException as exc:
            self.get_logger().warning(f"Patrol connection error: {exc}")
            self._record_failure("CONNECTION_ERROR")
            self._publish_result({
                "v": 1, "ts": round(time.time(), 3), "kind": "patrol",
                "request_id": req_id, "ok": False, "error_code": "CONNECTION_ERROR",
            })
        finally:
            with self._state_lock:
                self._in_flight = False

    def _run_gauge_job(self, payload: Dict[str, Any]) -> None:
        station = str(payload.get("station", "")).strip()
        mission_id = str(payload.get("mission_id") or self.mission_id)
        n_frames = int(np.clip(int(payload.get("n_frames", self.gauge_burst_count)), 1, 5))

        reg_entry = self.gauge_registry.get(station)
        gauge_meta = dict(self.default_gauge)
        if reg_entry is not None:
            gauge_meta.update({
                "gauge_id": reg_entry["gauge_id"],
                "type": reg_entry["type"],
                "min_angle_deg": reg_entry["min_angle_deg"],
                "max_angle_deg": reg_entry["max_angle_deg"],
                "min_value": reg_entry["min_value"],
                "max_value": reg_entry["max_value"],
                "unit": reg_entry["unit"],
            })
        if isinstance(payload.get("gauge"), dict):
            gauge_meta.update(payload["gauge"])

        # Capture distinct fresh frames at native camera resolution (no downscaling).
        jpegs: List[bytes] = []
        last_seq = 0
        cam_res = [0, 0]
        for idx in range(n_frames):
            if self._stop_event.is_set():
                return
            frame, seq, cam_res = self._get_fresh_frame_copy(
                min_seq=last_seq, wait_sec=self.gauge_frame_wait_sec
            )
            if frame is None:
                break
            last_seq = seq
            encoded = self._encode_jpeg(frame, self.gauge_jpeg_quality, max_size=None)
            if encoded is not None:
                jpegs.append(encoded)
            if idx + 1 < n_frames and self.gauge_burst_spacing_sec > 0.0:
                self._stop_event.wait(self.gauge_burst_spacing_sec)

        req_id = f"g-{uuid.uuid4().hex[:12]}"
        if not jpegs:
            self.get_logger().warning(f"Gauge job ({station or 'unnamed'}): no fresh camera frames available.")
            self._record_failure("NO_CAMERA_FRAME")
            self._publish_result({
                "v": 1, "ts": round(time.time(), 3), "kind": "gauge", "station": station,
                "request_id": req_id, "ok": False, "ai_status": "bad_image",
                "error_code": "NO_CAMERA_FRAME", "frames_sent": 0,
            })
            self._publish_ack(station, "bad_image", req_id, error_code="NO_CAMERA_FRAME")
            return

        if len(jpegs) < n_frames:
            self.get_logger().warning(
                f"Gauge job ({station or 'unnamed'}): captured {len(jpegs)}/{n_frames} fresh frames; proceeding."
            )

        meta = {
            "request_id": req_id,
            "robot_id": self.robot_id,
            "ts": round(time.time(), 3),
            "mission_id": mission_id,
            "station": station or None,
            "mode": "station",
            "gauge": gauge_meta,
        }
        files = [("images", (f"gauge_{i}.jpg", data, "image/jpeg")) for i, data in enumerate(jpegs)]

        max_attempts = 1 + self.gauge_max_retries
        last_err = "UNKNOWN_ERROR"
        last_http: Optional[int] = None

        with self._state_lock:
            self._in_flight = True
        try:
            for attempt in range(1, max_attempts + 1):
                if self._stop_event.is_set():
                    return
                try:
                    t0 = time.monotonic()
                    resp = self._session.post(
                        f"{self.ai_base_url}/v1/read/gauge",
                        headers=self._auth_headers(),
                        data={"meta": json.dumps(meta)},
                        files=files,
                        timeout=self.gauge_timeout_sec,
                    )
                    rtt_ms = int((time.monotonic() - t0) * 1000)
                    last_http = resp.status_code

                    if resp.status_code != 200:
                        code, emsg = _extract_error_code(resp)
                        last_err = code
                        self.get_logger().warning(
                            f"Gauge attempt {attempt}/{max_attempts} failed ({resp.status_code} {code}): {emsg}"
                        )
                    else:
                        try:
                            body = resp.json()
                        except ValueError:
                            last_err = "INVALID_JSON"
                            self.get_logger().warning(
                                f"Gauge attempt {attempt}/{max_attempts} returned invalid JSON (req={req_id})."
                            )
                        else:
                            valid, ai_status = validate_gauge_response(req_id, body)
                            if valid:
                                sanity_info = None
                                if reg_entry is not None and ai_status == "ok":
                                    is_sane, reason, is_alarm = check_reading_sanity(
                                        reg_entry,
                                        body.get("value"),
                                        prev_value=self._last_gauge_values.get(station),
                                    )
                                    sanity_info = {
                                        "sane": is_sane,
                                        "reason": reason,
                                        "alarm": is_alarm,
                                        "alarm_low": reg_entry["alarm_low"],
                                        "alarm_high": reg_entry["alarm_high"],
                                    }
                                    if is_sane:
                                        self._last_gauge_values[station] = float(body["value"])
                                self._record_success(body.get("inference_ms"))
                                result_msg = {
                                    "v": 1, "ts": round(time.time(), 3), "kind": "gauge",
                                    "station": station, "gauge_id": gauge_meta.get("gauge_id"),
                                    "request_id": req_id, "ok": True,
                                    "ai_status": ai_status, "attempts": attempt,
                                    "frames_sent": len(jpegs), "camera_resolution": cam_res,
                                    "rtt_ms": rtt_ms, "response": body,
                                }
                                if sanity_info is not None:
                                    result_msg["sanity"] = sanity_info
                                self._publish_result(result_msg)
                                self._publish_ack(
                                    station=station,
                                    ai_status=ai_status,
                                    req_id=req_id,
                                    value=body.get("value"),
                                    unit=str(body.get("unit", gauge_meta.get("unit", ""))),
                                    confidence=float(body["confidence"]),
                                )
                                self.get_logger().info(
                                    f"Gauge ok ({station or 'unnamed'}): ai_status={ai_status}, "
                                    f"value={body.get('value')} {body.get('unit', '')}, "
                                    f"conf={body.get('confidence')}, frames={len(jpegs)}, "
                                    f"attempts={attempt}, rtt={rtt_ms}ms"
                                )
                                return
                            last_err = ai_status
                            self.get_logger().warning(
                                f"Gauge attempt {attempt}/{max_attempts} failed validation: {ai_status} (req={req_id})."
                            )
                except requests.exceptions.Timeout:
                    last_err = "TIMEOUT"
                    self.get_logger().warning(
                        f"Gauge attempt {attempt}/{max_attempts} timed out after {self.gauge_timeout_sec:.1f}s (req={req_id})."
                    )
                except requests.exceptions.RequestException as exc:
                    last_err = "CONNECTION_ERROR"
                    self.get_logger().warning(
                        f"Gauge attempt {attempt}/{max_attempts} connection error: {exc}"
                    )

                if last_err not in RETRYABLE_ERROR_CODES or attempt >= max_attempts:
                    break
                if self.retry_backoff_sec > 0.0:
                    self._stop_event.wait(self.retry_backoff_sec)

            # All attempts exhausted or non-retryable error.
            self._record_failure(last_err)
            final_ai_status = "timeout" if last_err == "TIMEOUT" else "error"
            self._publish_result({
                "v": 1, "ts": round(time.time(), 3), "kind": "gauge",
                "station": station, "request_id": req_id, "ok": False,
                "ai_status": final_ai_status, "error_code": last_err,
                "http_status": last_http, "attempts": attempt,
                "frames_sent": len(jpegs), "camera_resolution": cam_res,
            })
            self._publish_ack(station, final_ai_status, req_id, error_code=last_err)
        finally:
            with self._state_lock:
                self._in_flight = False

    def _worker_loop(self) -> None:
        next_patrol = 0.0
        while not self._stop_event.is_set():
            try:
                job = self._cmd_queue.get(timeout=0.1)
                self._run_gauge_job(job)
                continue
            except queue.Empty:
                pass

            with self._state_lock:
                mode = self._mode
            if mode == "patrol" and time.monotonic() >= next_patrol:
                next_patrol = time.monotonic() + self.patrol_interval_sec
                self._run_patrol_once()

    def _health_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                # /health never requires X-API-Key per Contract v1.
                resp = requests.get(f"{self.ai_base_url}/health", timeout=self.health_timeout_sec)
                if resp.status_code == 200:
                    body = resp.json()
                    if isinstance(body, dict):
                        with self._state_lock:
                            self._server_reachable = True
                            self._server_status = str(body.get("status", "ok"))
                            models = body.get("models")
                            self._models = models if isinstance(models, dict) else {}
                    else:
                        with self._state_lock:
                            self._server_reachable = True
                            self._server_status = "invalid"
                else:
                    code, _ = _extract_error_code(resp)
                    with self._state_lock:
                        self._server_reachable = True
                        self._server_status = code
            except (requests.exceptions.RequestException, ValueError):
                with self._state_lock:
                    self._server_reachable = False
                    self._server_status = "unreachable"

            self._publish_status()
            self._health_wakeup.wait(timeout=self.health_interval_sec)
            self._health_wakeup.clear()

    def destroy_node(self) -> None:
        self._stop_event.set()
        self._health_wakeup.set()
        with self._frame_cond:
            self._frame_cond.notify_all()
        if self._worker_thread.is_alive():
            self._worker_thread.join(timeout=1.5)
        if self._health_thread.is_alive():
            self._health_thread.join(timeout=1.0)
        try:
            self._session.close()
        except Exception:
            pass
        super().destroy_node()


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = VisionGatewayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
