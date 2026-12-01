#!/usr/bin/env python3

import csv
import math
import os
import time
import threading
from datetime import datetime
import json

import cv2
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import Twist
from std_msgs.msg import String

CAMERA_JOINT = 'cam_stand_joint'
CAMERA_CONTROLLER_TOPIC = '/cam_stand_controller/joint_trajectory'
CAMERA_MIN_PITCH = -0.7854
CAMERA_MAX_PITCH = 0.2
CAMERA_COMMAND_DURATION = 2.0
CAMERA_TOLERANCE = 0.01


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
        self.declare_parameter('patrol_interval_sec', 0.0)
        self.declare_parameter('auto_dock_on_complete', True)
        self.declare_parameter('dock_x', 0.0)
        self.declare_parameter('dock_y', 0.0)
        self.declare_parameter('dock_yaw', 0.0)
        self.declare_parameter('dock_approach_dist', 0.85)
        self.declare_parameter('dock_reverse_speed', 0.12)

        self.use_thermal = bool(self.get_parameter('use_thermal').value)
        self.daemon_mode = bool(self.get_parameter('daemon_mode').value)
        self.auto_start = bool(self.get_parameter('auto_start').value)
        self.patrol_interval_sec = float(self.get_parameter('patrol_interval_sec').value)
        self.auto_dock_on_complete = bool(self.get_parameter('auto_dock_on_complete').value)

        self.bridge = CvBridge()

        self.latest_rgb = None
        self.latest_thermal = None
        self.rgb_time = None
        self.thermal_time = None

        self.latest_camera_pitch = None

        self.create_subscription(
            Image, '/camera/image', self.rgb_callback, 10
        )
        if self.use_thermal:
            self.create_subscription(
                Image, '/thermal/image', self.thermal_callback, 10
            )
        self.create_subscription(
            JointState, '/joint_states', self.camera_state_callback, 10
        )

        self.camera_command_pub = self.create_publisher(
            JointTrajectory, CAMERA_CONTROLLER_TOPIC, 10
        )

        self.mission_status_pub = self.create_publisher(
            String, '/mission/status', 10
        )

        self.mission_waypoints_pub = self.create_publisher(
            String, '/mission/waypoints', 10
        )
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_lock = threading.Lock()
        self.pending_cmd = None
        self.paused = False
        self.create_subscription(
            String, '/mission/cmd', self._mission_cmd_cb, 10
        )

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

    def camera_state_callback(self, msg):
        if CAMERA_JOINT not in msg.name:
            return

        index = msg.name.index(CAMERA_JOINT)

        if index < len(msg.position):
            self.latest_camera_pitch = float(msg.position[index])

    def get_camera_pitch(self, timeout_sec=3.0):
        start = time.monotonic()

        while time.monotonic() - start < timeout_sec:
            if self.latest_camera_pitch is not None:
                return self.latest_camera_pitch

            time.sleep(0.05)

        raise RuntimeError(
            f'Joint state for {CAMERA_JOINT} is not available'
        )

    def set_camera_pitch(self, pitch, timeout_sec=8.0):
        if not CAMERA_MIN_PITCH <= pitch <= CAMERA_MAX_PITCH:
            raise ValueError(
                f'Camera pitch must be between '
                f'{CAMERA_MIN_PITCH:.4f} and {CAMERA_MAX_PITCH:.4f} rad'
            )

        start = time.monotonic()

        while (
            self.camera_command_pub.get_subscription_count() == 0
            and time.monotonic() - start < 3.0
        ):
            time.sleep(0.05)

        if self.camera_command_pub.get_subscription_count() == 0:
            raise RuntimeError(
                f'No subscriber found on {CAMERA_CONTROLLER_TOPIC}'
            )

        trajectory = JointTrajectory()
        trajectory.joint_names = [CAMERA_JOINT]

        point = JointTrajectoryPoint()
        point.positions = [pitch]
        point.time_from_start = rclpy.duration.Duration(
            seconds=CAMERA_COMMAND_DURATION
        ).to_msg()

        trajectory.points = [point]
        self.camera_command_pub.publish(trajectory)

        start = time.monotonic()

        while time.monotonic() - start < timeout_sec:
            if (
                self.latest_camera_pitch is not None
                and abs(self.latest_camera_pitch - pitch) <= CAMERA_TOLERANCE
            ):
                return self.latest_camera_pitch

            time.sleep(0.05)

        raise RuntimeError(
            f'Camera stand did not reach target {pitch:.4f} rad '
            f'within {timeout_sec:.1f} s'
        )

    def get_robot_pose(self, timeout_sec=3.0):
        start = time.monotonic()

        while time.monotonic() - start < timeout_sec:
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
        start = time.monotonic()

        initial_rgb = self.rgb_time
        initial_thermal = self.thermal_time

        while time.monotonic() - start < timeout_sec:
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
            rgb = self.bridge.imgmsg_to_cv2(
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
    
    def publish_mission_status(self, state, station, index, total):
        completed_count = index + (1 if state == 'inspecting' else 0)
        progress = round((completed_count / total) * 100.0, 1) if total > 0 else 0.0
        if state == 'completed':
            progress = 100.0
        elif state == 'failed':
            progress = round((index / total) * 100.0, 1) if total > 0 else 0.0
        msg = String()
        msg.data = json.dumps({
            'state': state,
            'station': station,
            'index': index,
            'total': total,
            'progress': progress,
        })
        self.mission_status_pub.publish(msg)

    def publish_mission_waypoints(self, stations_dict):
        station_list = []
        for idx, (name, cfg) in enumerate(stations_dict.items()):
            station_list.append({
                'index': idx,
                'name': name,
                'x': round(float(cfg.get('x', 0.0)), 3),
                'y': round(float(cfg.get('y', 0.0)), 3),
                'yaw': round(float(cfg.get('yaw', 0.0)), 3),
                'camera_pitch': round(float(cfg.get('camera_pitch', 0.0)), 3),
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

    # --- Initial pose -------------------------------------------------------------
    # BasicNavigator.waitUntilNav2Active() publishes its default initial pose (0, 0, 0)
    # whenever no amcl_pose has been received yet. That silently moves the localization
    # estimate to the map origin if the robot is somewhere else.
    #   set_initial_pose:=true -> publish the pose given by initial_pose_x/y/yaw
    #   otherwise              -> publish nothing; AMCL must already have its own pose
    if mission.get_parameter('set_initial_pose').value:
        init_x = float(mission.get_parameter('initial_pose_x').value)
        init_y = float(mission.get_parameter('initial_pose_y').value)
        init_yaw = float(mission.get_parameter('initial_pose_yaw').value)

        initial_pose = mission.make_pose(init_x, init_y, init_yaw)
        # A zero stamp lets AMCL use its own (possibly simulated) clock.
        initial_pose.header.stamp = rclpy.time.Time().to_msg()
        navigator.setInitialPose(initial_pose)

        mission.get_logger().info(
            f'Initial pose will be published: x={init_x:.3f}, y={init_y:.3f}, '
            f'yaw={math.degrees(init_yaw):.2f} deg'
        )
    else:
        # Public flag of BasicNavigator: pretend a pose was already received so that the
        # default (0, 0, 0) pose is not published. The real pose is checked below.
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
            'camera_pitch',
            'actual_camera_pitch',
            'camera_pitch_error_rad',
            'actual_x',
            'actual_y',
            'actual_yaw',
            'position_error_m',
            'yaw_error_rad',
            'yaw_error_deg',
            'navigation_result',
            'capture_result',
            'timestamp'
        ])

        mission.get_logger().info('Setting camera stand to neutral at mission start')
        mission.set_camera_pitch(0.0)

        mission.get_logger().info(
            f'Starting inspection mission: {timestamp}'
        )

        station_names = list(stations.keys())
        total_stations = len(station_names)
        dock_x = float(mission.get_parameter('dock_x').value)
        dock_y = float(mission.get_parameter('dock_y').value)
        dock_yaw = float(mission.get_parameter('dock_yaw').value)

        idx = 0
        single_goto_mode = False
        dock_mode = False
        mission.paused = not mission.auto_start
        last_idle_since = time.monotonic()

        if total_stations > 0:
            init_state = 'navigating' if mission.auto_start else 'idle'
            mission.publish_mission_status(init_state, station_names[0], 0, total_stations)
            if not mission.auto_start:
                mission.get_logger().info(
                    'Mission daemon ready in IDLE state. Press Start / Go To Station / Dock on dashboard.'
                )

        while rclpy.ok():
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
                    last_idle_since = time.monotonic()
                    mission.publish_mission_status('docked', station_names[0], 0, total_stations)

            cmd = mission.pop_command()
            if cmd:
                cl = cmd.lower()
                if cl == 'pause':
                    mission.paused = True
                    mission.publish_mission_status('paused', station_names[idx], idx, total_stations)
                elif cl == 'resume':
                    mission.paused = False
                elif cl == 'start':
                    idx = 0
                    single_goto_mode = False
                    dock_mode = False
                    mission.paused = False
                    mission.get_logger().info('Full inspection patrol started via dashboard.')
                elif cl == 'cancel':
                    mission.paused = True
                    single_goto_mode = False
                    dock_mode = False
                    idx = 0
                    last_idle_since = time.monotonic()
                    mission.publish_mission_status('idle', station_names[0], 0, total_stations)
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

            if mission.paused and not dock_mode:
                if (
                    mission.daemon_mode
                    and mission.patrol_interval_sec > 0.0
                    and (time.monotonic() - last_idle_since) >= mission.patrol_interval_sec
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
                mission.publish_mission_status('docking', 'dock', idx, total_stations)
                approach_dist = float(mission.get_parameter('dock_approach_dist').value)
                rev_speed = abs(float(mission.get_parameter('dock_reverse_speed').value))
                pre_x = dock_x + approach_dist * math.cos(dock_yaw)
                pre_y = dock_y + approach_dist * math.sin(dock_yaw)
                mission.get_logger().info(
                    f'Stage 1 Docking: navigating & aligning outside dock at ({pre_x:.2f}, {pre_y:.2f}, {math.degrees(dock_yaw):.1f} deg)'
                )
                goal = mission.make_pose(pre_x, pre_y, dock_yaw)
                navigator.goToPose(goal)
                interrupted_dock = False
                while not navigator.isTaskComplete():
                    c = mission.pop_command()
                    if c:
                        cl = c.lower()
                        if cl == 'pause':
                            navigator.cancelTask()
                            mission.paused = True
                            mission.publish_mission_status('paused', 'dock', idx, total_stations)
                            interrupted_dock = True
                            break
                        elif cl == 'cancel':
                            navigator.cancelTask()
                            mission.paused = True
                            dock_mode = False
                            last_idle_since = time.monotonic()
                            mission.publish_mission_status('idle', station_names[0], 0, total_stations)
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
                if navigator.getResult() != TaskResult.SUCCEEDED:
                    mission.get_logger().warning('Pre-dock staging failed; returning to idle.')
                    dock_mode = False
                    mission.paused = True
                    last_idle_since = time.monotonic()
                    mission.publish_mission_status('idle', station_names[0], 0, total_stations)
                    continue

                # Stage 2: Straight reverse into dock box without turning inside tight clearance
                mission.get_logger().info(
                    f'Stage 2 Docking: reversing straight into dock ({dock_x:.2f}, {dock_y:.2f})'
                )
                rev_ok = False
                max_rev_sec = (approach_dist / max(rev_speed, 0.05)) + 4.0
                rev_start = time.monotonic()
                stop_twist = Twist()
                while rclpy.ok() and (time.monotonic() - rev_start) < max_rev_sec:
                    c = mission.pop_command()
                    if c:
                        cl = c.lower()
                        if cl in ('pause', 'cancel'):
                            mission.cmd_vel_pub.publish(stop_twist)
                            mission.paused = True
                            if cl == 'cancel':
                                dock_mode = False
                                last_idle_since = time.monotonic()
                                mission.publish_mission_status('idle', station_names[0], 0, total_stations)
                            else:
                                mission.publish_mission_status('paused', 'dock', idx, total_stations)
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
                last_idle_since = time.monotonic()
                mission.publish_mission_status('docked', 'dock', 0, total_stations)
                continue

            station_name = station_names[idx]
            station = stations[station_name]
            mission.publish_mission_status('navigating', station_name, idx, total_stations)
            target_x = float(station['x'])
            target_y = float(station['y'])
            target_yaw = float(station['yaw'])
            camera_pitch = float(station.get('camera_pitch', 0.0))

            mission.get_logger().info(f'Navigating to {station_name}')
            goal = mission.make_pose(target_x, target_y, target_yaw)
            navigator.goToPose(goal)
            interrupted = False

            while not navigator.isTaskComplete():
                c = mission.pop_command()
                if c:
                    cl = c.lower()
                    if cl == 'pause':
                        navigator.cancelTask()
                        mission.paused = True
                        mission.publish_mission_status('paused', station_name, idx, total_stations)
                        interrupted = True
                        break
                    elif cl == 'cancel':
                        navigator.cancelTask()
                        mission.paused = True
                        single_goto_mode = False
                        idx = 0
                        last_idle_since = time.monotonic()
                        mission.publish_mission_status('idle', station_names[0], 0, total_stations)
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
                continue

            result = navigator.getResult()

            if result != TaskResult.SUCCEEDED:
                mission.get_logger().error(f'{station_name}: navigation failed')
                mission.publish_mission_status('failed', station_name, idx, total_stations)
                writer.writerow([
                    station_name, target_x, target_y, target_yaw, camera_pitch,
                    '', '', '', '', '', '', '', '',
                    str(result), 'not_attempted', datetime.now().isoformat()
                ])
                csv_file.flush()
                if single_goto_mode:
                    single_goto_mode = False
                    mission.paused = True
                    last_idle_since = time.monotonic()
                    mission.publish_mission_status('idle', station_name, idx, total_stations)
                else:
                    idx += 1
                continue

            mission.get_logger().info(f'{station_name}: navigation succeeded')
            mission.publish_mission_status('inspecting', station_name, idx, total_stations)

            try:
                mission.get_logger().info(
                    f'{station_name}: setting camera pitch to '
                    f'{camera_pitch:.6f} rad ({math.degrees(camera_pitch):.2f} deg)'
                )
                actual_camera_pitch = mission.set_camera_pitch(camera_pitch)
                camera_pitch_error_rad = abs(actual_camera_pitch - camera_pitch)
                mission.get_logger().info(
                    f'{station_name}: camera pitch reached '
                    f'{actual_camera_pitch:.6f} rad ({math.degrees(actual_camera_pitch):.2f} deg), '
                    f'error={math.degrees(camera_pitch_error_rad):.2f} deg'
                )
            except Exception as exc:
                mission.get_logger().error(f'{station_name}: camera stand failed: {exc}')
                writer.writerow([
                    station_name, target_x, target_y, target_yaw, camera_pitch,
                    '', '', '', '', '', '', '', '',
                    'SUCCEEDED', f'camera_stand_failed: {exc}', datetime.now().isoformat()
                ])
                csv_file.flush()
                if single_goto_mode:
                    single_goto_mode = False
                    mission.paused = True
                    last_idle_since = time.monotonic()
                    mission.publish_mission_status('idle', station_name, idx, total_stations)
                else:
                    idx += 1
                continue

            try:
                actual_x, actual_y, actual_yaw = mission.get_robot_pose()
                position_error_m, yaw_error_rad, yaw_error_deg = mission.calculate_pose_error(
                    target_x, target_y, target_yaw, actual_x, actual_y, actual_yaw
                )
                mission.get_logger().info(
                    f'{station_name}: '
                    f'target=({target_x:.3f}, {target_y:.3f}, {math.degrees(target_yaw):.2f} deg), '
                    f'actual=({actual_x:.3f}, {actual_y:.3f}, {math.degrees(actual_yaw):.2f} deg), '
                    f'position_error={position_error_m:.3f} m, yaw_error={yaw_error_deg:.2f} deg'
                )
            except Exception as exc:
                mission.get_logger().warning(f'Could not read actual pose: {exc}')
                actual_x = actual_y = actual_yaw = ''
                position_error_m = yaw_error_rad = yaw_error_deg = ''

            capture_ok = mission.wait_for_images(timeout_sec=5.0)
            if capture_ok:
                capture_result, capture_error = mission.save_images(output_dir, station_name)
                if capture_result:
                    capture_status = 'saved'
                    mission.get_logger().info(
                        f'{station_name}: ' + ('RGB + thermal saved' if mission.use_thermal else 'RGB saved')
                    )
                else:
                    capture_status = f'failed: {capture_error}'
                    mission.get_logger().error(f'{station_name}: capture failed: {capture_error}')
            else:
                capture_status = 'timeout'
                mission.get_logger().error(f'{station_name}: image capture timeout')

            writer.writerow([
                station_name, target_x, target_y, target_yaw, camera_pitch,
                actual_camera_pitch, camera_pitch_error_rad,
                actual_x, actual_y, actual_yaw, position_error_m, yaw_error_rad, yaw_error_deg,
                'SUCCEEDED', capture_status, datetime.now().isoformat()
            ])
            csv_file.flush()

            if single_goto_mode:
                single_goto_mode = False
                mission.paused = True
                last_idle_since = time.monotonic()
                mission.publish_mission_status('idle', station_name, idx, total_stations)
            else:
                idx += 1

    try:
        mission.get_logger().info('Returning camera stand to neutral at mission end')
        mission.set_camera_pitch(0.0)
    except Exception as exc:
        mission.get_logger().error(f'Failed to return camera stand to neutral: {exc}')

    mission.get_logger().info(f'Inspection mission finished. Results: {output_dir}')

    if total_stations > 0:
        mission.publish_mission_status('completed', station_names[-1], total_stations - 1, total_stations)

    mission.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
