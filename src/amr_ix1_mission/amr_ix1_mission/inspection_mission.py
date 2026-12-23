#!/usr/bin/env python3

import csv
import json
import math
import os
import threading
import time
from datetime import datetime

import cv2
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, CompressedImage, Image, JointState
from std_msgs.msg import Bool, Float32, String
from tf2_ros import Buffer, TransformListener
from amr_ix1_mission.scheduler import MissionScheduler
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

# 0.0 rad on all 4 joints = Stowed / Folded on chassis (0.05 rad soft margin inside URDF limits)
ARM_JOINTS = [
    ('shoulder_joint',  -1.590000, 0.000000),
    ('elbow_joint',     -0.057500, 2.904000),
    ('cam_stand_joint', -0.473800, 1.154000),
    ('cam_box_joint',   -1.600000, 1.440000),
]
ARM_JOINT_NAMES = [j[0] for j in ARM_JOINTS]
ARM_JOINT_LIMITS = {j[0]: (j[1], j[2]) for j in ARM_JOINTS}

# 1) Stowed pose (0.0 rad): used at startup/idle, docking, charging, and mission end
STOWED_ARM_POSE = {
    'shoulder_joint':  0.0,
    'elbow_joint':     0.0,
    'cam_stand_joint': 0.0,
    'cam_box_joint':   0.0,
}

# 2) Deploy clearance pose: lifts arm safely above chassis before aiming at station target
DEPLOY_ARM_POSE = {
    'shoulder_joint':  -0.250000,
    'elbow_joint':      0.654000,
    'cam_stand_joint':  1.047000,
    'cam_box_joint':    0.000000,
}

# 3) Patrol pose: multi-joint open/angled camera pose during NAVIGATE for floor/safety/oil AI inspection
PATROL_ARM_POSE = {
    'shoulder_joint':  -0.350000,
    'elbow_joint':      0.850000,
    'cam_stand_joint':  0.950000,
    'cam_box_joint':   -0.120000,
}

CAMERA_CONTROLLER_TOPIC = '/cam_stand_controller/joint_trajectory'
CAMERA_COMMAND_DURATION = 3.5
CAMERA_TOLERANCE = 0.02
DEFAULT_NAV_TIMEOUT_SEC = 300.0
DEFAULT_ARM_TIMEOUT_SEC = 15.0


def _clamp_arm_targets(targets):
    clamped = {}
    for j in ARM_JOINT_NAMES:
        low, high = ARM_JOINT_LIMITS[j]
        clamped[j] = max(low, min(high, float(targets[j])))
    return clamped


def extract_station_arm_targets(station_cfg):
    """Extract all 4 joint targets supporting Schema v2 (arm + cam_box_angle), v1 flat, and legacy camera_pitch."""
    if isinstance(station_cfg.get('arm'), dict) or 'cam_box_angle' in station_cfg:
        arm_blk = station_cfg.get('arm') or {}
        targets = {
            'shoulder_joint':  arm_blk.get('shoulder', PATROL_ARM_POSE['shoulder_joint']),
            'elbow_joint':     arm_blk.get('elbow',    PATROL_ARM_POSE['elbow_joint']),
            'cam_stand_joint': arm_blk.get('wrist',    PATROL_ARM_POSE['cam_stand_joint']),
            'cam_box_joint':   station_cfg.get('cam_box_angle', PATROL_ARM_POSE['cam_box_joint']),
        }
        return _clamp_arm_targets(targets)

    has_4dof = any(k in station_cfg for k in ARM_JOINT_NAMES)
    if has_4dof:
        targets = {
            j: float(station_cfg.get(j, PATROL_ARM_POSE[j]))
            for j in ARM_JOINT_NAMES
        }
        return _clamp_arm_targets(targets)

    # Legacy YAML with camera_pitch only (relative to old zero -> shift by +1.047)
    legacy_pitch = float(station_cfg.get('camera_pitch', 0.0)) + 1.047
    targets = dict(PATROL_ARM_POSE)
    targets['cam_stand_joint'] = legacy_pitch
    return _clamp_arm_targets(targets)

class InspectionMission(Node):
    def __init__(self):
        super().__init__('inspection_mission')

        self.declare_parameter('waypoints_file', 'inspection_waypoints_cell_centers.yaml')
        self.declare_parameter('output_root', '~/inspection_runs')
        self.declare_parameter('use_thermal', True)
        self.declare_parameter('set_initial_pose', False)
        self.declare_parameter('initial_pose_x', 0.0)
        self.declare_parameter('initial_pose_y', 0.0)
        self.declare_parameter('initial_pose_yaw', 0.0)
        self.declare_parameter('confirm_start', False)

        self.declare_parameter('daemon_mode', True)
        self.declare_parameter('auto_start', False)
        self.declare_parameter('heartbeat_topic', '/mission/heartbeat')
        self.declare_parameter('patrol_interval_sec', 0.0)
        self.declare_parameter('auto_dock_on_complete', True)
        self.declare_parameter('dock_x', 0.0)
        self.declare_parameter('dock_y', 0.0)
        self.declare_parameter('dock_yaw', 0.0)
        self.declare_parameter('dock_approach_dist', 0.85)
        self.declare_parameter('dock_reverse_speed', 0.12)
        self.declare_parameter('battery_topic', '/battery_state')
        self.declare_parameter('battery_start_min', 30.0)
        self.declare_parameter('battery_return_min', 20.0)
        self.declare_parameter('battery_resume_min', 80.0)
        self.declare_parameter('schedule_file', '')
        self.declare_parameter('schedule_persist_path', '~/.ros/amr_ix1_schedule.yaml')
        self.declare_parameter('missed_schedule_policy', 'skip')

        # Timeouts & AI Server inspection handshake parameters
        self.declare_parameter('nav_timeout_sec', DEFAULT_NAV_TIMEOUT_SEC)
        self.declare_parameter('nav_max_retries', 2)
        self.declare_parameter('nav_recovery_spin_sec', 2.5)
        self.declare_parameter('nav_recovery_spin_wz', 0.4)
        self.declare_parameter('amcl_pose_topic', '/amcl_pose')
        self.declare_parameter('amcl_xy_cov_on', 0.50)
        self.declare_parameter('amcl_xy_cov_off', 0.25)
        self.declare_parameter('amcl_yaw_cov_on', 0.35)
        self.declare_parameter('amcl_yaw_cov_off', 0.15)
        self.declare_parameter('amcl_debounce_sec', 2.0)
        self.declare_parameter('amcl_jump_dist_m', 1.5)
        self.declare_parameter('relocalize_spin_sec', 6.0)
        self.declare_parameter('relocalize_spin_wz', 0.5)
        self.declare_parameter('arm_timeout_sec', DEFAULT_ARM_TIMEOUT_SEC)
        self.declare_parameter('wait_for_ai_ack', False)
        self.declare_parameter('ai_ack_timeout_sec', 10.0)
        self.declare_parameter('gauge_ack_retries', 1)
        self.declare_parameter('gauge_max_nudges', 2)
        self.declare_parameter('gauge_nudge_gain_pan', 0.12)
        self.declare_parameter('gauge_nudge_gain_tilt', 0.10)
        self.declare_parameter('gauge_nudge_max_step', 0.15)

        self.use_thermal = bool(self.get_parameter('use_thermal').value)
        self.daemon_mode = bool(self.get_parameter('daemon_mode').value)
        self.auto_start = bool(self.get_parameter('auto_start').value)
        self.heartbeat_topic = str(self.get_parameter('heartbeat_topic').value)
        self.patrol_interval_sec = float(self.get_parameter('patrol_interval_sec').value)
        self.auto_dock_on_complete = bool(self.get_parameter('auto_dock_on_complete').value)
        self.battery_topic = str(self.get_parameter('battery_topic').value)
        self.battery_start_min = float(self.get_parameter('battery_start_min').value)
        self.battery_return_min = float(self.get_parameter('battery_return_min').value)
        self.battery_resume_min = float(self.get_parameter('battery_resume_min').value)
        self.battery_pct = None
        self.battery_charging = False
        self.battery_resume_idx = None
        self.scheduler = None
        self.active_round_name = ''
        self.active_round_stations = []
        self.next_run = None
        self.nav_timeout_sec = float(self.get_parameter('nav_timeout_sec').value)
        self.nav_max_retries = max(0, int(self.get_parameter('nav_max_retries').value))
        self.nav_recovery_spin_sec = max(0.0, float(self.get_parameter('nav_recovery_spin_sec').value))
        self.nav_recovery_spin_wz = float(self.get_parameter('nav_recovery_spin_wz').value)
        self.amcl_pose_topic = str(self.get_parameter('amcl_pose_topic').value)
        self.amcl_xy_cov_on = float(self.get_parameter('amcl_xy_cov_on').value)
        self.amcl_xy_cov_off = float(self.get_parameter('amcl_xy_cov_off').value)
        self.amcl_yaw_cov_on = float(self.get_parameter('amcl_yaw_cov_on').value)
        self.amcl_yaw_cov_off = float(self.get_parameter('amcl_yaw_cov_off').value)
        self.amcl_debounce_sec = max(0.0, float(self.get_parameter('amcl_debounce_sec').value))
        self.amcl_jump_dist_m = max(0.1, float(self.get_parameter('amcl_jump_dist_m').value))
        self.relocalize_spin_sec = max(0.0, float(self.get_parameter('relocalize_spin_sec').value))
        self.relocalize_spin_wz = float(self.get_parameter('relocalize_spin_wz').value)
        self.amcl_xy_cov = None
        self.amcl_yaw_cov = None
        self.amcl_last_xy = None
        self.amcl_bad_since = None
        self.amcl_jump_latched = False
        self.arm_timeout_sec = float(self.get_parameter('arm_timeout_sec').value)
        self.wait_for_ai_ack = bool(self.get_parameter('wait_for_ai_ack').value)
        self.ai_ack_timeout_sec = float(self.get_parameter('ai_ack_timeout_sec').value)
        self.gauge_ack_retries = max(0, int(self.get_parameter('gauge_ack_retries').value))
        self.gauge_max_nudges = max(0, int(self.get_parameter('gauge_max_nudges').value))
        self.gauge_nudge_gain_pan = float(self.get_parameter('gauge_nudge_gain_pan').value)
        self.gauge_nudge_gain_tilt = float(self.get_parameter('gauge_nudge_gain_tilt').value)
        self.gauge_nudge_max_step = max(0.01, float(self.get_parameter('gauge_nudge_max_step').value))
        self.ai_ack_data = {}

        self.bridge = CvBridge()

        self.latest_rgb = None
        self.latest_thermal = None
        self.rgb_time = None
        self.thermal_time = None

        self.latest_arm_positions = {}
        self.arm_moving = False

        self.create_subscription(
            CompressedImage, '/camera/image/compressed', self.rgb_callback, 10
        )
        if self.use_thermal:
            self.create_subscription(
                Image, '/thermal/image', self.thermal_callback, 10
            )
        self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 10
        )

        self.arm_command_pub = self.create_publisher(
            JointTrajectory, CAMERA_CONTROLLER_TOPIC, 10
        )

        self.heartbeat_pub = self.create_publisher(
            Bool, self.heartbeat_topic, 10
        )
        self.create_timer(0.5, self._publish_heartbeat)
        self.mission_status_pub = self.create_publisher(
            String, '/mission/status', 10
        )

        self.create_subscription(
            String, '/mission/schedule_cmd', self._schedule_cmd_cb, 10
        )
        self.battery_alert_pub = self.create_publisher(
            String, '/events/alerts', 10
        )
        self.create_subscription(
            BatteryState, self.battery_topic, self._battery_cb, 10
        )
        self.create_subscription(
            PoseWithCovarianceStamped, self.amcl_pose_topic, self._amcl_cb, 10
        )

        self.mission_waypoints_pub = self.create_publisher(
            String, '/mission/waypoints', 10
        )

        # AI server control & acknowledgment topics
        self.ai_cmd_pub = self.create_publisher(
            String, '/ai/inspect_cmd', 10
        )
        self.readings_pub = self.create_publisher(
            String, '/inspection/readings', 10
        )
        self.latest_ch4_ppm = None
        self._gas_samples = []
        self.create_subscription(Float32, '/gas/ch4', self._ch4_cb, 10)
        self.ai_ack_lock = threading.Lock()
        self.ai_ack_received = False
        self.ai_ack_station = ''
        self.create_subscription(
            String, '/ai/inspect_ack', self._ai_ack_cb, 10
        )

        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_lock = threading.Lock()
        self.pending_cmd = None
        self.paused = False
        self.estop_latched = False
        self.create_subscription(
            String, '/mission/cmd', self._mission_cmd_cb, 10
        )
        estop_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            Bool, '/estop/state', self._estop_state_cb, estop_qos
        )

    def _ai_ack_cb(self, msg):
        status = ''
        station = ''
        data = {}
        try:
            parsed = json.loads(msg.data)
            if isinstance(parsed, dict):
                data = parsed
            status = str(data.get('status', data.get('result', ''))).strip().lower()
            station = str(data.get('station', '')).strip()
        except Exception:
            status = msg.data.strip().lower()

        if status in ('ok', 'done', 'complete', 'completed', 'ready', 'true', '1', 'low_confidence', 'not_found', 'bad_image', 'error'):
            with self.ai_ack_lock:
                self.ai_ack_received = True
                self.ai_ack_station = station
                self.ai_ack_data = data
            self.get_logger().info(
                f'Received /ai/inspect_ack (station={station or "any"}, status={status}, ai_status={data.get("ai_status", status)})'
            )

    def _ch4_cb(self, msg):
        try:
            val = float(msg.data)
        except Exception:
            return
        self.latest_ch4_ppm = val
        self._gas_samples.append(val)
        if len(self._gas_samples) > 200:
            self._gas_samples = self._gas_samples[-200:]

    def publish_gas_reading(self, station_name, samples):
        if not samples:
            return
        mean_ppm = round(sum(samples) / len(samples), 2)
        peak_ppm = round(max(samples), 2)
        payload = {
            'v': 1,
            'ts': round(time.time(), 3),
            'station': station_name,
            'check': 'gas',
            'mean_ppm': mean_ppm,
            'peak_ppm': peak_ppm,
            'unit': 'ppm',
            'samples': len(samples),
            'status': 'ok',
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.readings_pub.publish(msg)
        self.get_logger().info(
            f'{station_name} [GAS]: mean={mean_ppm} ppm peak={peak_ppm} ppm ({len(samples)} samples)'
        )

    def publish_gauge_reading(self, station_name, ack_data, fallback_status='unreadable'):
        ai_status = str(ack_data.get('ai_status', fallback_status)).strip() if isinstance(ack_data, dict) else fallback_status
        payload = {
            'v': 1,
            'ts': round(time.time(), 3),
            'station': station_name,
            'gauge_id': str(ack_data.get('gauge_id', '')) if isinstance(ack_data, dict) else '',
            'value': ack_data.get('value') if isinstance(ack_data, dict) else None,
            'unit': str(ack_data.get('unit', '')) if isinstance(ack_data, dict) else '',
            'confidence': ack_data.get('confidence') if isinstance(ack_data, dict) else None,
            'status': ai_status,
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.readings_pub.publish(msg)

    def nudge_toward_gauge_bbox(self, ack_data):
        if not isinstance(ack_data, dict):
            return False
        bbox = ack_data.get('gauge_bbox')
        img_size = ack_data.get('image_size')
        if not (isinstance(bbox, (list, tuple)) and len(bbox) == 4):
            return False
        if not (isinstance(img_size, (list, tuple)) and len(img_size) == 2):
            return False
        w, h = float(img_size[0]), float(img_size[1])
        if w <= 0.0 or h <= 0.0:
            return False
        cx = ((float(bbox[0]) + float(bbox[2])) * 0.5) / w - 0.5
        cy = ((float(bbox[1]) + float(bbox[3])) * 0.5) / h - 0.5
        cur = self.get_arm_positions(timeout_sec=1.5)
        if not cur:
            return False
        d_pan = max(-self.gauge_nudge_max_step, min(self.gauge_nudge_max_step, -cx * self.gauge_nudge_gain_pan))
        d_tilt = max(-self.gauge_nudge_max_step, min(self.gauge_nudge_max_step, cy * self.gauge_nudge_gain_tilt))
        target = dict(cur)
        target['cam_box_joint'] = target.get('cam_box_joint', 0.0) + d_pan
        target['cam_stand_joint'] = target.get('cam_stand_joint', 0.0) + d_tilt
        self.get_logger().info(f'Nudging camera toward gauge_bbox (d_pan={d_pan:.3f}, d_tilt={d_tilt:.3f})')
        return self.set_arm_positions(target, timeout_sec=min(self.arm_timeout_sec, 6.0))

    def publish_ai_mode(self, command, station='', index=0):
        msg = String()
        msg.data = json.dumps({
            'command': command,
            'station': station,
            'index': index,
            'ts': round(time.time(), 3),
        })
        self.ai_cmd_pub.publish(msg)

    def wait_for_ai_server_ack(self, station_name):
        if not self.wait_for_ai_ack:
            return 'skipped'

        start_ns = self.get_clock().now().nanoseconds
        timeout_ns = int(self.ai_ack_timeout_sec * 1e9)
        while rclpy.ok():
            with self.ai_ack_lock:
                if self.ai_ack_received and (
                    not self.ai_ack_station or self.ai_ack_station == station_name
                ):
                    return 'acked'
            if (self.get_clock().now().nanoseconds - start_ns) >= timeout_ns:
                break
            time.sleep(0.05)

        self.get_logger().warning(
            f'{station_name}: AI server ack timed out after {self.ai_ack_timeout_sec:.1f} s (ROS clock); continuing.'
        )
        return 'timeout'

    def _schedule_cmd_cb(self, msg):
        if self.scheduler is None:
            return
        try:
            payload = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warning(f'Rejected malformed /mission/schedule_cmd JSON: {exc}')
            return
        ok, err = self.scheduler.apply_update(payload)
        if not ok:
            self.get_logger().warning(f'Rejected /mission/schedule_cmd: {err}')
            return
        self.next_run = self.scheduler.next_run_info()
        self.get_logger().info(f'Schedule updated and persisted (next_run={self.next_run})')

    def _battery_cb(self, msg):
        if msg.percentage is not None and math.isfinite(msg.percentage):
            pct = float(msg.percentage)
            self.battery_pct = pct * 100.0 if pct <= 1.0 else pct
        self.battery_charging = (
            msg.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING
        )

    def publish_battery_alert(self, alert_type, severity, message, threshold, active=True):
        payload = {
            'v': 1,
            'ts': round(time.time(), 3),
            'id': f'{alert_type}_{int(time.time())}',
            'type': alert_type,
            'severity': severity,
            'active': active,
            'station': '',
            'value': round(self.battery_pct, 1) if self.battery_pct is not None else None,
            'threshold': threshold,
            'unit': '%',
            'evidence_image_path': '',
            'ack': False,
            'message': message,
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.battery_alert_pub.publish(msg)

    def battery_ok_to_start(self):
        return self.battery_pct is None or self.battery_pct >= self.battery_start_min

    def battery_needs_return(self):
        return self.battery_pct is not None and self.battery_pct <= self.battery_return_min

    def battery_ready_to_resume(self):
        return self.battery_pct is not None and self.battery_pct >= self.battery_resume_min

    def publish_mission_alert(self, alert_type, severity, message, station='', active=True):
        payload = {
            'v': 1,
            'ts': round(time.time(), 3),
            'id': f'{alert_type}_{int(time.time())}',
            'type': alert_type,
            'severity': severity,
            'active': active,
            'station': station,
            'value': None,
            'threshold': None,
            'unit': '',
            'evidence_image_path': '',
            'ack': False,
            'message': message,
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.battery_alert_pub.publish(msg)

    def recover_nav(self, spin_sec=None, spin_wz=None):
        dur = self.nav_recovery_spin_sec if spin_sec is None else max(0.0, float(spin_sec))
        wz = self.nav_recovery_spin_wz if spin_wz is None else float(spin_wz)
        stop = Twist()
        if dur <= 0.0 or self.estop_latched:
            self.cmd_vel_pub.publish(stop)
            return
        start = self.now_sec()
        tw = Twist()
        tw.angular.z = wz
        while rclpy.ok() and (self.now_sec() - start) < dur:
            if self.estop_latched:
                break
            self.cmd_vel_pub.publish(tw)
            time.sleep(0.05)
        self.cmd_vel_pub.publish(stop)

    def _amcl_cb(self, msg):
        cov = msg.pose.covariance
        if len(cov) >= 36:
            self.amcl_xy_cov = float(cov[0]) + float(cov[7])
            self.amcl_yaw_cov = float(cov[35])
            bad = (self.amcl_xy_cov >= self.amcl_xy_cov_on) or (self.amcl_yaw_cov >= self.amcl_yaw_cov_on)
            ok = (self.amcl_xy_cov <= self.amcl_xy_cov_off) and (self.amcl_yaw_cov <= self.amcl_yaw_cov_off)
            if bad:
                if self.amcl_bad_since is None:
                    self.amcl_bad_since = self.now_sec()
            elif ok:
                self.amcl_bad_since = None
        pos = msg.pose.pose.position
        xy = (float(pos.x), float(pos.y))
        if self.amcl_last_xy is not None:
            jump = math.hypot(xy[0] - self.amcl_last_xy[0], xy[1] - self.amcl_last_xy[1])
            if jump >= self.amcl_jump_dist_m:
                self.amcl_jump_latched = True
                self.get_logger().warning(f'AMCL pose jump detected: {jump:.2f} m')
        self.amcl_last_xy = xy

    def is_localization_lost(self):
        if self.amcl_jump_latched:
            return True
        if self.amcl_bad_since is not None:
            return (self.now_sec() - self.amcl_bad_since) >= self.amcl_debounce_sec
        return False

    def attempt_relocalize(self, station=''):
        self.cmd_vel_pub.publish(Twist())
        self.publish_mission_alert(
            'localization_lost',
            'critical',
            f'Localization lost (xy_cov={self.amcl_xy_cov}, yaw_cov={self.amcl_yaw_cov}, jump={self.amcl_jump_latched}); rotating to re-localize',
            station=station,
        )
        self.get_logger().warning(
            f'Localization lost (xy_cov={self.amcl_xy_cov}, yaw_cov={self.amcl_yaw_cov}, jump={self.amcl_jump_latched}); spinning in place to re-localize'
        )
        self.recover_nav(spin_sec=self.relocalize_spin_sec, spin_wz=self.relocalize_spin_wz)
        cov_ok = (
            self.amcl_xy_cov is not None
            and self.amcl_yaw_cov is not None
            and self.amcl_xy_cov <= self.amcl_xy_cov_off
            and self.amcl_yaw_cov <= self.amcl_yaw_cov_off
        )
        if cov_ok:
            self.amcl_jump_latched = False
            self.amcl_bad_since = None
            self.publish_mission_alert(
                'localization_lost',
                'info',
                'Localization recovered after spin-in-place recovery.',
                station=station,
                active=False,
            )
            return True
        return False

    def _publish_heartbeat(self):
        msg = Bool()
        msg.data = True
        self.heartbeat_pub.publish(msg)

    def _estop_state_cb(self, msg):
        latched = bool(msg.data)
        if latched and not self.estop_latched:
            self.estop_latched = True
            self.paused = True
            self.freeze_arm()
            self.get_logger().error('E-STOP LATCHED: arm trajectory frozen in place.')
        elif not latched and self.estop_latched:
            self.estop_latched = False
            self.get_logger().warning('E-STOP UNLATCHED: mission commands re-enabled.')

    def freeze_arm(self):
        """Hold current joint positions immediately when E-stop triggers."""
        if not all(j in self.latest_arm_positions for j in ARM_JOINT_NAMES):
            return
        if self.arm_command_pub.get_subscription_count() == 0:
            return
        traj = JointTrajectory()
        traj.joint_names = list(ARM_JOINT_NAMES)
        pt = JointTrajectoryPoint()
        pt.positions = [float(self.latest_arm_positions[j]) for j in ARM_JOINT_NAMES]
        pt.time_from_start = rclpy.duration.Duration(seconds=0.1).to_msg()
        traj.points = [pt]
        self.arm_command_pub.publish(traj)

    def _mission_cmd_cb(self, msg):
        try:
            data = json.loads(msg.data)
            cmd = str(data.get('command', '')).strip()
        except Exception:
            cmd = msg.data.strip()
        if not cmd:
            return
        with self.cmd_lock:
            self.pending_cmd = cmd
        self.get_logger().info(f'Received /mission/cmd: {cmd}')

    def pop_command(self):
        with self.cmd_lock:
            cmd = self.pending_cmd
            self.pending_cmd = None
            return cmd

    def rgb_callback(self, msg):
        self.latest_rgb = msg
        self.rgb_time = self.get_clock().now()

    def thermal_callback(self, msg):
        self.latest_thermal = msg
        self.thermal_time = self.get_clock().now()

    def joint_state_callback(self, msg):
        for idx, name in enumerate(msg.name):
            if name in ARM_JOINT_LIMITS and idx < len(msg.position):
                self.latest_arm_positions[name] = float(msg.position[idx])

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def elapsed_since(self, start_sec: float) -> float:
        return max(0.0, self.now_sec() - start_sec)

    def get_arm_positions(self, timeout_sec=3.0):
        start = self.now_sec()

        while self.now_sec() - start < timeout_sec:
            if all(j in self.latest_arm_positions for j in ARM_JOINT_NAMES):
                return {j: self.latest_arm_positions[j] for j in ARM_JOINT_NAMES}
            time.sleep(0.05)

        missing = [j for j in ARM_JOINT_NAMES if j not in self.latest_arm_positions]
        raise RuntimeError(
            f'Joint states missing for: {", ".join(missing)}'
        )

    def set_arm_positions(self, target_positions, timeout_sec=8.0):
        for joint_name in ARM_JOINT_NAMES:
            val = float(target_positions[joint_name])
            low, high = ARM_JOINT_LIMITS[joint_name]
            if not (low <= val <= high):
                raise ValueError(
                    f'{joint_name} must be between {low:.4f} and {high:.4f} rad (got {val:.4f})'
                )

        # Skip trajectory command if already within tolerance
        if all(
            j in self.latest_arm_positions
            and abs(self.latest_arm_positions[j] - target_positions[j]) <= CAMERA_TOLERANCE
            for j in ARM_JOINT_NAMES
        ):
            return {j: self.latest_arm_positions[j] for j in ARM_JOINT_NAMES}

        start = self.now_sec()
        while (
            self.arm_command_pub.get_subscription_count() == 0
            and self.now_sec() - start < 3.0
        ):
            time.sleep(0.05)

        if self.arm_command_pub.get_subscription_count() == 0:
            raise RuntimeError(
                f'No subscriber found on {CAMERA_CONTROLLER_TOPIC}'
            )

        trajectory = JointTrajectory()
        trajectory.joint_names = list(ARM_JOINT_NAMES)

        point = JointTrajectoryPoint()
        point.positions = [float(target_positions[j]) for j in ARM_JOINT_NAMES]
        point.time_from_start = rclpy.duration.Duration(
            seconds=CAMERA_COMMAND_DURATION
        ).to_msg()

        trajectory.points = [point]
        self.arm_moving = True
        try:
            self.arm_command_pub.publish(trajectory)

            start = self.now_sec()
            while self.now_sec() - start < timeout_sec:
                if self.estop_latched:
                    self.freeze_arm()
                    raise RuntimeError('Arm motion aborted: E-STOP latched')
                if all(
                    j in self.latest_arm_positions
                    and abs(self.latest_arm_positions[j] - target_positions[j]) <= CAMERA_TOLERANCE
                    for j in ARM_JOINT_NAMES
                ):
                    return {j: self.latest_arm_positions[j] for j in ARM_JOINT_NAMES}
                time.sleep(0.05)

            unreached = {
                j: (round(target_positions[j], 4), round(self.latest_arm_positions.get(j, float('nan')), 4))
                for j in ARM_JOINT_NAMES
                if j not in self.latest_arm_positions
                or abs(self.latest_arm_positions[j] - target_positions[j]) > CAMERA_TOLERANCE
            }
            raise RuntimeError(
                f'Camera arm did not reach target within {timeout_sec:.1f} s: {unreached}'
            )
        finally:
            self.arm_moving = False

    def is_arm_stowed(self):
        """Return True iff all 4 arm joints have feedback and sit within tolerance of 0.0 rad."""
        if not all(j in self.latest_arm_positions for j in ARM_JOINT_NAMES):
            return False
        return all(
            abs(self.latest_arm_positions[j] - STOWED_ARM_POSE[j]) <= CAMERA_TOLERANCE
            for j in ARM_JOINT_NAMES
        )

    def get_arm_state(self):
        """Return current arm_state for /mission/status: stowed | moving | deployed | unknown."""
        if self.arm_moving:
            return 'moving'
        if not all(j in self.latest_arm_positions for j in ARM_JOINT_NAMES):
            return 'unknown'
        if self.is_arm_stowed():
            return 'stowed'
        return 'deployed'

    def set_arm_stowed(self, timeout_sec=None, retries=1):
        """Fold arm completely to 0.0 rad on all 4 joints with bounded retry (never on E-stop)."""
        t_out = self.arm_timeout_sec if timeout_sec is None else timeout_sec
        last_exc = None
        for attempt in range(max(0, int(retries)) + 1):
            try:
                return self.set_arm_positions(STOWED_ARM_POSE, timeout_sec=t_out)
            except Exception as exc:
                last_exc = exc
                if self.estop_latched or attempt >= max(0, int(retries)):
                    raise
                self.get_logger().warning(
                    f"Arm stow attempt {attempt + 1} failed ({exc}); retrying..."
                )
                time.sleep(0.3)
        raise last_exc

    def ensure_stowed_before_navigate(self, timeout_sec=None):
        """Hard interlock: verify arm is stowed at 0.0 rad before allowing any base navigation."""
        if self.is_arm_stowed():
            return
        self.set_arm_stowed(timeout_sec=timeout_sec)
        if not self.is_arm_stowed():
            raise RuntimeError('Hard interlock: arm is NOT stowed at 0.0 rad; navigation blocked.')

    def dwell_with_interrupt(self, dwell_sec):
        """Wait dwell_sec at station after aiming while allowing immediate cancel/pause interrupt."""
        if dwell_sec <= 0.0:
            return None
        start = self.now_sec()
        while rclpy.ok() and (self.now_sec() - start) < dwell_sec:
            with self.cmd_lock:
                pending = (self.pending_cmd or '').lower()
            if pending in ('cancel', 'pause', 'dock') or pending.startswith('goto:'):
                return self.pop_command()
            time.sleep(0.05)
        return None

    def get_robot_pose(self, timeout_sec=3.0):
        start = self.now_sec()

        while self.now_sec() - start < timeout_sec:
            if self.tf_buffer.can_transform(
                'map',
                'base_footprint',
                rclpy.time.Time()
            ):
                transform = self.tf_buffer.lookup_transform(
                    'map',
                    'base_footprint',
                    rclpy.time.Time()
                )

                x = transform.transform.translation.x
                y = transform.transform.translation.y

                q = transform.transform.rotation
                yaw = math.atan2(
                    2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z)
                )

                return x, y, yaw
            time.sleep(0.05)

        raise RuntimeError(
            'TF map -> base_footprint not available within timeout'
        )

    @staticmethod
    def calculate_pose_error(
        target_x,
        target_y,
        target_yaw,
        actual_x,
        actual_y,
        actual_yaw
    ):
        dx = actual_x - target_x
        dy = actual_y - target_y

        position_error = math.hypot(dx, dy)

        yaw_error = math.atan2(
            math.sin(actual_yaw - target_yaw),
            math.cos(actual_yaw - target_yaw)
        )

        yaw_error_deg = math.degrees(abs(yaw_error))

        return position_error, abs(yaw_error), yaw_error_deg

    def wait_for_images(self, timeout_sec=5.0):
        start = self.now_sec()

        initial_rgb = self.rgb_time
        initial_thermal = self.thermal_time

        while self.now_sec() - start < timeout_sec:
            time.sleep(0.05)

            rgb_fresh = (
                self.latest_rgb is not None
                and self.rgb_time != initial_rgb
            )

            thermal_fresh = (not self.use_thermal) or (
                self.latest_thermal is not None
                and self.thermal_time != initial_thermal
            )

            if rgb_fresh and thermal_fresh:
                return True

        return False

    def save_images(self, output_dir, station_name):
        if self.latest_rgb is None or (
            self.use_thermal and self.latest_thermal is None
        ):
            return False, 'Missing image frame'

        try:
            rgb = self.bridge.compressed_imgmsg_to_cv2(
                self.latest_rgb,
                desired_encoding='bgr8'
            )

            rgb_path = os.path.join(
                output_dir, f'{station_name}_rgb.png'
            )

            if not cv2.imwrite(rgb_path, rgb):
                return False, 'Failed to save RGB image'

            if self.use_thermal:
                thermal = self.bridge.imgmsg_to_cv2(
                    self.latest_thermal,
                    desired_encoding='passthrough'
                )
                thermal_path = os.path.join(
                    output_dir, f'{station_name}_thermal.png'
                )

                if not cv2.imwrite(thermal_path, thermal):
                    return False, 'Failed to save thermal image'

            return True, ''

        except Exception as exc:
            return False, str(exc)

    def make_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()

        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0

        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)

        return pose

    def publish_mission_status(self, state, station, index, total, phase=None):
        completed_count = index + (1 if state == 'inspecting' else 0)
        progress = round((completed_count / total) * 100.0, 1) if total > 0 else 0.0
        if state == 'completed':
            progress = 100.0
        elif state == 'failed':
            progress = round((index / total) * 100.0, 1) if total > 0 else 0.0
        msg = String()
        msg.data = json.dumps({
            'state': state,
            'phase': phase or state.upper(),
            'arm_state': self.get_arm_state(),
            'station': station,
            'index': index,
            'total': total,
            'progress': progress,
            'next_run': self.next_run,
            'battery_pct': round(self.battery_pct, 1) if self.battery_pct is not None else None,
            'charging': self.battery_charging,
        })
        self.mission_status_pub.publish(msg)

    def publish_mission_waypoints(self, stations_dict):
        station_list = []
        for idx, (name, cfg) in enumerate(stations_dict.items()):
            arm_targets = extract_station_arm_targets(cfg)
            station_list.append({
                'index': idx,
                'name': name,
                'x': round(float(cfg.get('x', 0.0)), 3),
                'y': round(float(cfg.get('y', 0.0)), 3),
                'yaw': round(float(cfg.get('yaw', 0.0)), 3),
                'dwell': round(float(cfg.get('dwell', 2.0)), 2),
                'camera_pitch': round(arm_targets['cam_stand_joint'], 3),
                'shoulder_joint': round(arm_targets['shoulder_joint'], 3),
                'elbow_joint': round(arm_targets['elbow_joint'], 3),
                'cam_stand_joint': round(arm_targets['cam_stand_joint'], 3),
                'cam_box_joint': round(arm_targets['cam_box_joint'], 3),
            })
        msg = String()
        msg.data = json.dumps({
            'frame': 'map',
            'total': len(station_list),
            'stations': station_list,
        })
        self.mission_waypoints_pub.publish(msg)


def resolve_waypoints_path(waypoints_file):
    """Absolute path -> used as is; a bare name -> looked up in the package config directory."""
    waypoints_file = os.path.expanduser(waypoints_file)

    if os.path.isabs(waypoints_file):
        return waypoints_file

    package_root = get_package_share_directory('amr_ix1_mission')
    return os.path.join(package_root, 'config', waypoints_file)


def load_waypoints(waypoints_file):
    yaml_path = resolve_waypoints_path(waypoints_file)

    with open(yaml_path, 'r', encoding='utf-8') as file:
        data = yaml.safe_load(file)

    return data['stations']


def main():
    rclpy.init()

    mission = InspectionMission()
    navigator = BasicNavigator()

    executor = MultiThreadedExecutor()
    executor.add_node(mission)

    executor_thread = threading.Thread(
        target=executor.spin,
        daemon=True
    )
    executor_thread.start()

    stations = load_waypoints(mission.get_parameter('waypoints_file').value)

    mission.publish_mission_waypoints(stations)

    if mission.get_parameter('set_initial_pose').value:
        init_x = float(mission.get_parameter('initial_pose_x').value)
        init_y = float(mission.get_parameter('initial_pose_y').value)
        init_yaw = float(mission.get_parameter('initial_pose_yaw').value)

        initial_pose = mission.make_pose(init_x, init_y, init_yaw)
        initial_pose.header.stamp = rclpy.time.Time().to_msg()
        navigator.setInitialPose(initial_pose)

        mission.get_logger().info(
            f'Initial pose will be published: x={init_x:.3f}, y={init_y:.3f}, '
            f'yaw={math.degrees(init_yaw):.2f} deg'
        )
    else:
        navigator.initial_pose_received = True

    navigator.waitUntilNav2Active()

    try:
        start_x, start_y, start_yaw = mission.get_robot_pose(timeout_sec=15.0)
    except RuntimeError as exc:
        mission.get_logger().error(
            f'No localization estimate (map -> base_footprint): {exc}. '
            'Set the pose with 2D Pose Estimate in RViz, or run with '
            '-p set_initial_pose:=true -p initial_pose_x:=... -p initial_pose_y:=... '
            '-p initial_pose_yaw:=...'
        )
        mission.destroy_node()
        rclpy.shutdown()
        return

    mission.get_logger().info(
        f'Start pose in map: x={start_x:.3f}, y={start_y:.3f}, '
        f'yaw={math.degrees(start_yaw):.2f} deg'
    )

    if mission.get_parameter('confirm_start').value:
        try:
            input(
                'Check that this pose matches the real robot position '
                '(ENTER to start, Ctrl+C to abort): '
            )
        except (KeyboardInterrupt, EOFError):
            mission.get_logger().info('Mission aborted by the operator')
            mission.destroy_node()
            rclpy.shutdown()
            return

    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')

    output_root = os.path.expanduser(mission.get_parameter('output_root').value)
    output_dir = os.path.join(output_root, timestamp)

    os.makedirs(output_dir, exist_ok=True)

    csv_path = os.path.join(output_dir, 'inspection_log.csv')

    with open(csv_path, 'w', newline='', encoding='utf-8') as csv_file:
        writer = csv.writer(csv_file)

        writer.writerow([
            'station',
            'target_x',
            'target_y',
            'target_yaw',
            'target_shoulder_joint',
            'target_elbow_joint',
            'target_cam_stand_joint',
            'target_cam_box_joint',
            'actual_shoulder_joint',
            'actual_elbow_joint',
            'actual_cam_stand_joint',
            'actual_cam_box_joint',
            'max_joint_error_rad',
            'actual_x',
            'actual_y',
            'actual_yaw',
            'position_error_m',
            'yaw_error_rad',
            'yaw_error_deg',
            'navigation_result',
            'capture_result',
            'ai_ack_result',
            'timestamp'
        ])

        mission.get_logger().info('Ensuring 4-DOF arm starts in STOWED pose (0.0 rad)')
        mission.set_arm_stowed()
        mission.publish_ai_mode('standby')

        mission.get_logger().info(
            f'Starting inspection mission: {timestamp}'
        )

        def _safe_stow(reason):
            if mission.estop_latched:
                mission.freeze_arm()
                return
            try:
                mission.set_arm_stowed()
            except Exception as exc:
                mission.get_logger().error(f'ARM FAULT: could not stow arm ({reason}): {exc}')

        station_names = list(stations.keys())
        sched_file = str(mission.get_parameter('schedule_file').value).strip()
        if not sched_file:
            try:
                from ament_index_python.packages import get_package_share_directory
                sched_file = os.path.join(
                    get_package_share_directory('amr_ix1_mission'),
                    'config', 'mission_schedule.yaml'
                )
            except Exception:
                sched_file = ''
        sched_persist = str(mission.get_parameter('schedule_persist_path').value)
        sched_policy = str(mission.get_parameter('missed_schedule_policy').value).strip().lower()
        try:
            mission.scheduler = MissionScheduler(
                sched_file, sched_persist, valid_stations=station_names,
                policy_override=sched_policy or None
            )
            mission.next_run = mission.scheduler.next_run_info()
            mission.get_logger().info(f'MissionScheduler ready (next_run={mission.next_run})')
        except Exception as exc:
            mission.get_logger().warning(f'MissionScheduler disabled: {exc}')
        total_stations = len(station_names)
        dock_x = float(mission.get_parameter('dock_x').value)
        dock_y = float(mission.get_parameter('dock_y').value)
        dock_yaw = float(mission.get_parameter('dock_yaw').value)

        idx = 0
        single_goto_mode = False
        dock_mode = False
        mission.paused = not mission.auto_start
        last_idle_since = mission.now_sec()

        if total_stations > 0:
            init_state = 'navigating' if mission.auto_start else 'idle'
            init_phase = 'NAVIGATE' if mission.auto_start else 'IDLE'
            mission.publish_mission_status(
                init_state, station_names[0], 0, total_stations, phase=init_phase
            )
            if not mission.auto_start:
                mission.get_logger().info(
                    'Mission daemon ready in IDLE state (arm stowed at 0.0 rad).'
                )

        try:
            while rclpy.ok():
                if mission.estop_latched:
                    mission.paused = True
                    time.sleep(0.1)
                    continue
                if idx >= total_stations:
                    if mission.auto_dock_on_complete and not dock_mode:
                        mission.get_logger().info('Patrol complete; returning to Dock station.')
                        dock_mode = True
                        idx = 0
                    else:
                        if not mission.daemon_mode:
                            break
                        idx = 0
                        mission.paused = True
                        last_idle_since = mission.now_sec()
                        mission.publish_mission_status(
                            'docked', station_names[0], 0, total_stations, phase='DOCKED'
                        )

                cmd = mission.pop_command()
                if cmd:
                    cl = cmd.lower()
                    if cl == 'pause':
                        mission.paused = True
                        _safe_stow('pause')
                        mission.publish_mission_status(
                            'paused', station_names[idx], idx, total_stations, phase='PAUSED'
                        )
                    elif cl == 'resume':
                        if not mission.battery_ok_to_start():
                            mission.get_logger().warning(
                                f'Refusing resume: battery {mission.battery_pct:.1f}% < start threshold {mission.battery_start_min:.1f}%'
                            )
                            mission.publish_battery_alert(
                                'battery_start_refused', 'warning',
                                f'Resume refused: battery {mission.battery_pct:.1f}% below {mission.battery_start_min:.1f}%',
                                mission.battery_start_min,
                            )
                        else:
                            mission.paused = False
                    elif cl == 'start':
                        if not mission.battery_ok_to_start():
                            mission.get_logger().warning(
                                f'Refusing start: battery {mission.battery_pct:.1f}% < start threshold {mission.battery_start_min:.1f}%'
                            )
                            mission.publish_battery_alert(
                                'battery_start_refused', 'warning',
                                f'Start refused: battery {mission.battery_pct:.1f}% below {mission.battery_start_min:.1f}%',
                                mission.battery_start_min,
                            )
                        else:
                            idx = 0
                            mission.battery_resume_idx = None
                            single_goto_mode = False
                            dock_mode = False
                            mission.paused = False
                            mission.get_logger().info('Full inspection patrol started via dashboard.')
                    elif cl == 'cancel':
                        mission.paused = True
                        single_goto_mode = False
                        dock_mode = False
                        mission.battery_resume_idx = None
                        idx = 0
                        last_idle_since = mission.now_sec()
                        mission.publish_ai_mode('standby')
                        _safe_stow('cancel')
                        mission.publish_mission_status(
                            'idle', station_names[0], 0, total_stations, phase='IDLE'
                        )
                    elif cl == 'dock':
                        single_goto_mode = False
                        mission.paused = False
                        dock_mode = True
                    elif cl.startswith('goto:'):
                        target_st = cmd.split(':', 1)[1].strip()
                        if target_st in stations:
                            idx = station_names.index(target_st)
                            dock_mode = False
                            mission.paused = False
                            single_goto_mode = True
                        else:
                            mission.get_logger().warning(f'Unknown goto station: {target_st}')

                if not mission.paused and not dock_mode and mission.battery_needs_return():
                    mission.battery_resume_idx = idx
                    single_goto_mode = False
                    dock_mode = True
                    mission.get_logger().warning(
                        f'Battery {mission.battery_pct:.1f}% <= return threshold {mission.battery_return_min:.1f}%; '
                        f'returning to dock to charge (will resume at station index {idx}).'
                    )
                    mission.publish_battery_alert(
                        'battery_return_to_dock', 'warning',
                        f'Battery {mission.battery_pct:.1f}% <= {mission.battery_return_min:.1f}%; returning to dock to charge',
                        mission.battery_return_min,
                    )

                if mission.paused and not dock_mode:
                    if mission.battery_resume_idx is not None and mission.battery_ready_to_resume():
                        idx = mission.battery_resume_idx
                        mission.battery_resume_idx = None
                        mission.paused = False
                        mission.get_logger().info(
                            f'Battery charged to {mission.battery_pct:.1f}% (>= {mission.battery_resume_min:.1f}%); '
                            f'resuming round at station index {idx}.'
                        )
                        mission.publish_battery_alert(
                            'battery_return_to_dock', 'info',
                            f'Battery charged to {mission.battery_pct:.1f}%; resuming inspection round',
                            mission.battery_resume_min,
                            active=False,
                        )
                        continue
                    if mission.daemon_mode and mission.scheduler is not None:
                        mission.next_run = mission.scheduler.next_run_info()
                        due = mission.scheduler.due_round()
                        if due is not None:
                            if not mission.battery_ok_to_start():
                                mission.get_logger().warning(
                                    f"Scheduled round '{due['name']}' deferred: battery below {mission.battery_start_min:.1f}%"
                                )
                            else:
                                mission.scheduler.mark_started(due['name'])
                                mission.next_run = mission.scheduler.next_run_info()
                                mission.active_round_name = due['name']
                                mission.active_round_stations = due['stations'] or list(station_names)
                                idx = 0
                                single_goto_mode = False
                                dock_mode = False
                                mission.paused = False
                                mission.get_logger().info(f"Starting scheduled round '{due['name']}'")
                                continue
                    if (
                        mission.daemon_mode
                        and mission.patrol_interval_sec > 0.0
                        and (mission.now_sec() - last_idle_since) >= mission.patrol_interval_sec
                    ):
                        mission.get_logger().info(
                            f'Scheduled patrol interval ({mission.patrol_interval_sec}s) reached; starting patrol.'
                        )
                        idx = 0
                        single_goto_mode = False
                        dock_mode = False
                        mission.paused = False
                    else:
                        time.sleep(0.1)
                        continue

                if dock_mode:
                    mission.publish_ai_mode('standby', 'dock', idx)
                    try:
                        mission.get_logger().info('Hard interlock check: stowing 4-DOF arm before docking')
                        mission.ensure_stowed_before_navigate()
                    except Exception as exc:
                        mission.get_logger().error(f'Docking blocked by stow interlock: {exc}')
                        dock_mode = False
                        mission.paused = True
                        last_idle_since = mission.now_sec()
                        mission.publish_mission_status(
                            'idle', station_names[0], 0, total_stations, phase='IDLE'
                        )
                        continue

                    mission.publish_mission_status('docking', 'dock', idx, total_stations, phase='DOCKING')
                    approach_dist = float(mission.get_parameter('dock_approach_dist').value)
                    rev_speed = abs(float(mission.get_parameter('dock_reverse_speed').value))
                    pre_x = dock_x + approach_dist * math.cos(dock_yaw)
                    pre_y = dock_y + approach_dist * math.sin(dock_yaw)
                    mission.get_logger().info(
                        f'Stage 1 Docking: navigating & aligning outside dock at ({pre_x:.2f}, {pre_y:.2f}, {math.degrees(dock_yaw):.1f} deg)'
                    )
                    goal = mission.make_pose(pre_x, pre_y, dock_yaw)
                    navigator.goToPose(goal)
                    dock_nav_start = mission.now_sec()
                    interrupted_dock = False
                    dock_nav_timed_out = False
                    while not navigator.isTaskComplete():
                        if (mission.now_sec() - dock_nav_start) > mission.nav_timeout_sec:
                            navigator.cancelTask()
                            mission.get_logger().error('Pre-dock navigation timed out.')
                            dock_nav_timed_out = True
                            break
                        c = mission.pop_command()
                        if c:
                            cl = c.lower()
                            if cl == 'pause':
                                navigator.cancelTask()
                                mission.paused = True
                                _safe_stow('dock_pause')
                                mission.publish_mission_status('paused', 'dock', idx, total_stations, phase='PAUSED')
                                interrupted_dock = True
                                break
                            elif cl == 'cancel':
                                navigator.cancelTask()
                                mission.paused = True
                                dock_mode = False
                                last_idle_since = mission.now_sec()
                                _safe_stow('dock_cancel')
                                mission.publish_mission_status('idle', station_names[0], 0, total_stations, phase='IDLE')
                                interrupted_dock = True
                                break
                            elif cl == 'start':
                                navigator.cancelTask()
                                dock_mode = False
                                idx = 0
                                mission.paused = False
                                interrupted_dock = True
                                break
                            elif cl.startswith('goto:'):
                                target_st = c.split(':', 1)[1].strip()
                                if target_st in stations:
                                    navigator.cancelTask()
                                    dock_mode = False
                                    idx = station_names.index(target_st)
                                    single_goto_mode = True
                                    mission.paused = False
                                    interrupted_dock = True
                                    break
                        time.sleep(0.1)
                    if interrupted_dock:
                        continue
                    if dock_nav_timed_out or navigator.getResult() != TaskResult.SUCCEEDED:
                        mission.get_logger().warning('Pre-dock staging failed; returning to idle.')
                        dock_mode = False
                        mission.paused = True
                        last_idle_since = mission.now_sec()
                        mission.publish_mission_status('idle', station_names[0], 0, total_stations, phase='IDLE')
                        continue

                    mission.get_logger().info(
                        f'Stage 2 Docking: reversing straight into dock ({dock_x:.2f}, {dock_y:.2f})'
                    )
                    rev_ok = False
                    max_rev_sec = (approach_dist / max(rev_speed, 0.05)) + 4.0
                    rev_start = mission.now_sec()
                    stop_twist = Twist()
                    while rclpy.ok() and (mission.now_sec() - rev_start) < max_rev_sec:
                        c = mission.pop_command()
                        if c:
                            cl = c.lower()
                            if cl in ('pause', 'cancel'):
                                mission.cmd_vel_pub.publish(stop_twist)
                                mission.paused = True
                                _safe_stow('reverse_dock_abort')
                                if cl == 'cancel':
                                    dock_mode = False
                                    last_idle_since = mission.now_sec()
                                    mission.publish_mission_status('idle', station_names[0], 0, total_stations, phase='IDLE')
                                else:
                                    mission.publish_mission_status('paused', 'dock', idx, total_stations, phase='PAUSED')
                                interrupted_dock = True
                                break
                        try:
                            cur_x, cur_y, _ = mission.get_robot_pose()
                            rem_dist = math.hypot(dock_x - cur_x, dock_y - cur_y)
                            if rem_dist <= 0.06:
                                rev_ok = True
                                break
                        except Exception:
                            pass
                        twist = Twist()
                        twist.linear.x = -rev_speed
                        mission.cmd_vel_pub.publish(twist)
                        time.sleep(0.05)

                    mission.cmd_vel_pub.publish(stop_twist)
                    if interrupted_dock:
                        continue
                    mission.get_logger().info(
                        'Robot docked in reverse successfully.' if rev_ok else 'Reverse dock completed (timeout/settled).'
                    )
                    dock_mode = False
                    if not mission.daemon_mode:
                        break
                    mission.paused = True
                    last_idle_since = mission.now_sec()
                    mission.publish_mission_status('docked', 'dock', 0, total_stations, phase='DOCKED')
                    continue

                station_name = station_names[idx]
                station = stations[station_name]
                target_x = float(station['x'])
                target_y = float(station['y'])
                target_yaw = float(station['yaw'])
                dwell_sec = float(station.get('dwell', 2.0))
                arm_targets = extract_station_arm_targets(station)

                # --- STATE 1: NAVIGATE (Arm in PATROL pose + external AI floor/safety scan) ---
                mission.publish_ai_mode('patrol_scan', station_name, idx)
                try:
                    mission.set_arm_positions(PATROL_ARM_POSE, timeout_sec=mission.arm_timeout_sec)
                except Exception as exc:
                    mission.get_logger().error(f'{station_name}: navigation blocked, arm could not reach PATROL pose: {exc}')
                    mission.publish_mission_status('failed', station_name, idx, total_stations, phase='FAILED')
                    writer.writerow([
                        station_name, target_x, target_y, target_yaw,
                        arm_targets['shoulder_joint'], arm_targets['elbow_joint'],
                        arm_targets['cam_stand_joint'], arm_targets['cam_box_joint'],
                        '', '', '', '', '',
                        '', '', '', '', '', '',
                        f'interlock_blocked: {exc}', 'not_attempted', 'skipped', datetime.now().isoformat()
                    ])
                    csv_file.flush()
                    if single_goto_mode:
                        single_goto_mode = False
                        mission.paused = True
                        last_idle_since = mission.now_sec()
                        mission.publish_mission_status('idle', station_name, idx, total_stations, phase='IDLE')
                    else:
                        idx += 1
                    continue

                mission.publish_mission_status('navigating', station_name, idx, total_stations, phase='NAVIGATE')
                mission.get_logger().info(f'{station_name} [NAVIGATE]: arm in PATROL pose, driving to goal')
                goal = mission.make_pose(target_x, target_y, target_yaw)
                max_attempts = mission.nav_max_retries + 1
                nav_timed_out = False
                interrupted = False
                result = None

                for nav_attempt in range(max_attempts):
                    navigator.goToPose(goal)
                    nav_start = mission.now_sec()
                    nav_timed_out = False

                    while not navigator.isTaskComplete():
                        if mission.is_localization_lost():
                            navigator.cancelTask()
                            mission.cmd_vel_pub.publish(Twist())
                            if mission.attempt_relocalize(station=station_name):
                                mission.get_logger().info(f'{station_name} [NAVIGATE]: re-localized; retrying goal')
                                nav_timed_out = False
                                result = TaskResult.CANCELED
                                break
                            mission.get_logger().error(
                                f'{station_name} [NAVIGATE]: re-localization failed; returning to dock'
                            )
                            mission.publish_mission_alert(
                                'localization_lost',
                                'critical',
                                f'Re-localization failed near {station_name}; returning to dock',
                                station=station_name,
                            )
                            single_goto_mode = False
                            dock_mode = True
                            interrupted = True
                            break
                        if (mission.now_sec() - nav_start) > mission.nav_timeout_sec:
                            navigator.cancelTask()
                            nav_timed_out = True
                            mission.get_logger().error(
                                f'{station_name} [NAVIGATE]: timed out after {mission.nav_timeout_sec:.1f} s '
                                f'(attempt {nav_attempt + 1}/{max_attempts})'
                            )
                            break
                        c = mission.pop_command()
                        if c:
                            cl = c.lower()
                            if cl == 'pause':
                                navigator.cancelTask()
                                mission.paused = True
                                _safe_stow('nav_pause')
                                mission.publish_mission_status('paused', station_name, idx, total_stations, phase='PAUSED')
                                interrupted = True
                                break
                            elif cl == 'cancel':
                                navigator.cancelTask()
                                mission.paused = True
                                single_goto_mode = False
                                idx = 0
                                last_idle_since = mission.now_sec()
                                mission.publish_ai_mode('standby')
                                _safe_stow('nav_cancel')
                                mission.publish_mission_status('idle', station_names[0], 0, total_stations, phase='IDLE')
                                interrupted = True
                                break
                            elif cl == 'dock':
                                navigator.cancelTask()
                                single_goto_mode = False
                                dock_mode = True
                                interrupted = True
                                break
                            elif cl.startswith('goto:'):
                                target_st = c.split(':', 1)[1].strip()
                                if target_st in stations:
                                    navigator.cancelTask()
                                    idx = station_names.index(target_st)
                                    single_goto_mode = True
                                    interrupted = True
                                    break
                        time.sleep(0.1)

                    if interrupted:
                        break

                    result = navigator.getResult()
                    if not nav_timed_out and result == TaskResult.SUCCEEDED:
                        break

                    if nav_attempt < mission.nav_max_retries:
                        reason = 'TIMEOUT' if nav_timed_out else str(result)
                        mission.get_logger().warning(
                            f'{station_name} [NAVIGATE]: failed ({reason}); running recovery and retrying '
                            f'({nav_attempt + 2}/{max_attempts})'
                        )
                        mission.recover_nav()

                if interrupted:
                    continue

                if nav_timed_out or result != TaskResult.SUCCEEDED:
                    fail_reason = 'TIMEOUT' if nav_timed_out else str(result)
                    mission.get_logger().error(
                        f'{station_name} [NAVIGATE]: failed after {max_attempts} attempt(s) ({fail_reason}); skipping station'
                    )
                    mission.publish_mission_alert(
                        'nav_goal_failed',
                        'warning',
                        f'Skipping {station_name} after {max_attempts} failed nav attempt(s): {fail_reason}',
                        station=station_name,
                    )
                    _safe_stow('nav_failed')
                    mission.publish_mission_status('failed', station_name, idx, total_stations, phase='FAILED')
                    writer.writerow([
                        station_name, target_x, target_y, target_yaw,
                        arm_targets['shoulder_joint'], arm_targets['elbow_joint'],
                        arm_targets['cam_stand_joint'], arm_targets['cam_box_joint'],
                        '', '', '', '', '',
                        '', '', '', '', '', '',
                        fail_reason, 'not_attempted', 'skipped', datetime.now().isoformat()
                    ])
                    csv_file.flush()
                    if single_goto_mode:
                        single_goto_mode = False
                        mission.paused = True
                        last_idle_since = mission.now_sec()
                        mission.publish_mission_status('idle', station_name, idx, total_stations, phase='IDLE')
                    else:
                        idx += 1
                    continue

                # --- STATE 2: ARRIVED ---
                mission.get_logger().info(f'{station_name} [ARRIVED]: base settled at station')
                mission.publish_mission_status('inspecting', station_name, idx, total_stations, phase='ARRIVED')

                try:
                    actual_x, actual_y, actual_yaw = mission.get_robot_pose()
                    position_error_m, yaw_error_rad, yaw_error_deg = mission.calculate_pose_error(
                        target_x, target_y, target_yaw, actual_x, actual_y, actual_yaw
                    )
                    mission.get_logger().info(
                        f'{station_name} [ARRIVED]: '
                        f'target=({target_x:.3f}, {target_y:.3f}, {math.degrees(target_yaw):.2f} deg), '
                        f'actual=({actual_x:.3f}, {actual_y:.3f}, {math.degrees(actual_yaw):.2f} deg), '
                        f'position_error={position_error_m:.3f} m, yaw_error={yaw_error_deg:.2f} deg'
                    )
                except Exception as exc:
                    mission.get_logger().warning(f'Could not read actual pose: {exc}')
                    actual_x = actual_y = actual_yaw = ''
                    position_error_m = yaw_error_rad = yaw_error_deg = ''

                # --- STATE 3: DEPLOY ---
                mission.publish_mission_status('inspecting', station_name, idx, total_stations, phase='DEPLOY')
                try:
                    if mission.is_arm_stowed():
                        mission.get_logger().info(f'{station_name} [DEPLOY]: arm folded, lifting above chassis')
                        mission.set_arm_positions(DEPLOY_ARM_POSE, timeout_sec=mission.arm_timeout_sec)
                    else:
                        mission.get_logger().info(f'{station_name} [DEPLOY]: arm already raised (PATROL pose), skipping deploy detour')
                except Exception as exc:
                    mission.get_logger().error(f'{station_name} [DEPLOY]: failed: {exc}; stowing arm')
                    _safe_stow('deploy_failed')
                    writer.writerow([
                        station_name, target_x, target_y, target_yaw,
                        arm_targets['shoulder_joint'], arm_targets['elbow_joint'],
                        arm_targets['cam_stand_joint'], arm_targets['cam_box_joint'],
                        '', '', '', '', '',
                        actual_x, actual_y, actual_yaw, position_error_m, yaw_error_rad, yaw_error_deg,
                        'SUCCEEDED', f'deploy_failed: {exc}', 'skipped', datetime.now().isoformat()
                    ])
                    csv_file.flush()
                    if single_goto_mode:
                        single_goto_mode = False
                        mission.paused = True
                        last_idle_since = mission.now_sec()
                        mission.publish_mission_status('idle', station_name, idx, total_stations, phase='IDLE')
                    else:
                        idx += 1
                    continue

                # --- STATE 4: AIM (+ dwell settle) ---
                mission.publish_mission_status('inspecting', station_name, idx, total_stations, phase='AIM')
                try:
                    formatted_targets = ', '.join(
                        f'{j}={math.degrees(arm_targets[j]):.1f} deg' for j in ARM_JOINT_NAMES
                    )
                    mission.get_logger().info(
                        f'{station_name} [AIM]: moving arm to ({formatted_targets}), dwell={dwell_sec:.2f} s'
                    )
                    actual_arm = mission.set_arm_positions(arm_targets, timeout_sec=mission.arm_timeout_sec)
                    max_joint_err = max(
                        abs(actual_arm[j] - arm_targets[j]) for j in ARM_JOINT_NAMES
                    )
                    mission.get_logger().info(
                        f'{station_name} [AIM]: settled (max_error={math.degrees(max_joint_err):.2f} deg), dwelling {dwell_sec:.2f} s'
                    )
                except Exception as exc:
                    mission.get_logger().error(f'{station_name} [AIM]: failed: {exc}; stowing arm')
                    _safe_stow('aim_failed')
                    writer.writerow([
                        station_name, target_x, target_y, target_yaw,
                        arm_targets['shoulder_joint'], arm_targets['elbow_joint'],
                        arm_targets['cam_stand_joint'], arm_targets['cam_box_joint'],
                        '', '', '', '', '',
                        actual_x, actual_y, actual_yaw, position_error_m, yaw_error_rad, yaw_error_deg,
                        'SUCCEEDED', f'aim_failed: {exc}', 'skipped', datetime.now().isoformat()
                    ])
                    csv_file.flush()
                    if single_goto_mode:
                        single_goto_mode = False
                        mission.paused = True
                        last_idle_since = mission.now_sec()
                        mission.publish_mission_status('idle', station_name, idx, total_stations, phase='IDLE')
                    else:
                        idx += 1
                    continue

                dwell_interrupt = mission.dwell_with_interrupt(dwell_sec)
                if dwell_interrupt:
                    cl = dwell_interrupt.lower()
                    _safe_stow(f'dwell_{cl}')
                    if cl == 'pause':
                        mission.paused = True
                        mission.publish_mission_status('paused', station_name, idx, total_stations, phase='PAUSED')
                    elif cl == 'cancel':
                        mission.paused = True
                        single_goto_mode = False
                        idx = 0
                        last_idle_since = mission.now_sec()
                        mission.publish_ai_mode('standby')
                        mission.publish_mission_status('idle', station_names[0], 0, total_stations, phase='IDLE')
                    elif cl == 'dock':
                        single_goto_mode = False
                        dock_mode = True
                    elif cl.startswith('goto:'):
                        target_st = dwell_interrupt.split(':', 1)[1].strip()
                        if target_st in stations:
                            idx = station_names.index(target_st)
                            single_goto_mode = True
                    continue

                # --- STATE 5: CAPTURE ---
                st_checks = stations[station_name].get('checks')
                if not isinstance(st_checks, list) or not st_checks:
                    st_checks = ['gauge', 'leak', 'gas', 'thermal'] if station_name in ('pump_1', 'pump_2') else ['leak', 'gas', 'thermal']
                st_checks = [str(c).strip().lower() for c in st_checks]
                mission.get_logger().info(f'{station_name} [CAPTURE]: checks={st_checks}')
                mission.publish_mission_status('inspecting', station_name, idx, total_stations, phase='CAPTURE')
                if 'gas' in st_checks:
                    samples = list(mission._gas_samples[-20:])
                    if not samples and mission.latest_ch4_ppm is not None:
                        samples = [mission.latest_ch4_ppm]
                    mission.publish_gas_reading(station_name, samples)
                    mission._gas_samples.clear()
                with mission.ai_ack_lock:
                    mission.ai_ack_received = False
                    mission.ai_ack_station = ''
                if 'gauge' in st_checks:
                    mission.publish_ai_mode('high_fps_inspect', station_name, idx)
                elif 'leak' in st_checks:
                    mission.publish_ai_mode('patrol_scan', station_name, idx)

                capture_ok = mission.wait_for_images(timeout_sec=5.0)
                if capture_ok:
                    capture_result, capture_error = mission.save_images(output_dir, station_name)
                    if capture_result:
                        capture_status = 'saved'
                        mission.get_logger().info(
                            f'{station_name} [CAPTURE]: ' + ('RGB + thermal saved' if mission.use_thermal else 'RGB saved')
                        )
                    else:
                        capture_status = f'failed: {capture_error}'
                        mission.get_logger().error(f'{station_name} [CAPTURE]: failed: {capture_error}')
                else:
                    capture_status = 'timeout'
                    mission.get_logger().error(f'{station_name} [CAPTURE]: image capture timeout')

                ai_ack_status = 'skipped'
                if 'gauge' in st_checks:
                    ai_ack_status = mission.wait_for_ai_server_ack(station_name)
                if 'gauge' in st_checks and mission.wait_for_ai_ack:
                    ack_data = dict(mission.ai_ack_data)
                    ai_status = str(ack_data.get('ai_status', '')).strip().lower()
                    retries_left = mission.gauge_ack_retries
                    nudges_left = mission.gauge_max_nudges
                    while rclpy.ok() and ai_status != 'ok':
                        if ai_ack_status == 'timeout' and retries_left > 0:
                            retries_left -= 1
                            with mission.ai_ack_lock:
                                mission.ai_ack_received = False
                                mission.ai_ack_station = ''
                                mission.ai_ack_data = {}
                            mission.publish_ai_mode('high_fps_inspect', station_name, idx)
                            ai_ack_status = mission.wait_for_ai_server_ack(station_name)
                            ack_data = dict(mission.ai_ack_data)
                            ai_status = str(ack_data.get('ai_status', '')).strip().lower()
                            continue
                        if ai_status in ('low_confidence', 'not_found') and nudges_left > 0:
                            if not mission.nudge_toward_gauge_bbox(ack_data):
                                break
                            nudges_left -= 1
                            with mission.ai_ack_lock:
                                mission.ai_ack_received = False
                                mission.ai_ack_station = ''
                                mission.ai_ack_data = {}
                            mission.publish_ai_mode('high_fps_inspect', station_name, idx)
                            ai_ack_status = mission.wait_for_ai_server_ack(station_name)
                            ack_data = dict(mission.ai_ack_data)
                            ai_status = str(ack_data.get('ai_status', '')).strip().lower()
                            continue
                        break
                    mission.publish_gauge_reading(
                        station_name,
                        ack_data,
                        fallback_status=('timeout' if ai_ack_status == 'timeout' else 'unreadable'),
                    )
                mission.publish_ai_mode('standby', station_name, idx)

                # --- STATE 6: RETURN TO PATROL (stow only when a single goto ends in IDLE) ---
                if single_goto_mode:
                    mission.publish_mission_status('inspecting', station_name, idx, total_stations, phase='STOW')
                else:
                    mission.publish_mission_status('inspecting', station_name, idx, total_stations, phase='PATROL')
                try:
                    if single_goto_mode:
                        mission.get_logger().info(f'{station_name} [STOW]: single goto done, folding arm to 0.0 rad')
                        mission.set_arm_stowed()
                    else:
                        mission.get_logger().info(f'{station_name} [PATROL]: raising arm back to PATROL pose for next leg')
                        mission.set_arm_positions(PATROL_ARM_POSE, timeout_sec=mission.arm_timeout_sec)
                except Exception as exc:
                    mission.get_logger().error(f'{station_name} [STATE 6]: arm move failed: {exc}')

                # --- STATE 7: NEXT ---
                mission.publish_mission_status('inspecting', station_name, idx, total_stations, phase='NEXT')
                writer.writerow([
                    station_name, target_x, target_y, target_yaw,
                    arm_targets['shoulder_joint'], arm_targets['elbow_joint'],
                    arm_targets['cam_stand_joint'], arm_targets['cam_box_joint'],
                    actual_arm['shoulder_joint'], actual_arm['elbow_joint'],
                    actual_arm['cam_stand_joint'], actual_arm['cam_box_joint'],
                    max_joint_err,
                    actual_x, actual_y, actual_yaw, position_error_m, yaw_error_rad, yaw_error_deg,
                    'SUCCEEDED', capture_status, ai_ack_status, datetime.now().isoformat()
                ])
                csv_file.flush()

                if single_goto_mode:
                    single_goto_mode = False
                    mission.paused = True
                    last_idle_since = mission.now_sec()
                    mission.publish_mission_status('idle', station_name, idx, total_stations, phase='IDLE')
                else:
                    idx += 1
        except KeyboardInterrupt:
            mission.get_logger().info('Mission interrupted; stowing arm before shutdown.')
        finally:
            try:
                mission.get_logger().info('Ensuring 4-DOF camera arm is STOWED (0.0 rad) on exit/abort')
                mission.publish_ai_mode('standby')
                mission.set_arm_stowed()
            except Exception as exc:
                mission.get_logger().error(f'Failed to stow camera arm on exit/abort: {exc}')

    mission.get_logger().info(f'Inspection mission finished. Results: {output_dir}')

    if total_stations > 0:
        mission.publish_mission_status(
            'completed', station_names[-1], total_stations - 1, total_stations, phase='COMPLETED'
        )

    mission.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
