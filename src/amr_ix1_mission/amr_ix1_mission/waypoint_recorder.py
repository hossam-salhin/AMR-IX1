#!/usr/bin/env python3

import math
import threading
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from tf2_ros import Buffer, TransformListener

# 0.0 rad on all 4 joints = Stowed / Folded on chassis (0.05 rad soft margin inside URDF limits)
ARM_JOINTS = [
    ('shoulder_joint',  -1.590000, 0.000000, 'Shoulder (Up/Down)'),
    ('elbow_joint',     -0.057500, 2.904000, 'Elbow (Up/Down)'),
    ('cam_stand_joint', -0.473800, 1.154000, 'Wrist / Camera Pitch (Up/Down)'),
    ('cam_box_joint',   -1.600000, 1.440000, 'Camera Box Pan (Left/Right)'),
]
ARM_JOINT_NAMES = [j[0] for j in ARM_JOINTS]
ARM_JOINT_LIMITS = {j[0]: (j[1], j[2]) for j in ARM_JOINTS}

STOWED_ARM_POSE = {
    'shoulder_joint':  0.0,
    'elbow_joint':     0.0,
    'cam_stand_joint': 0.0,
    'cam_box_joint':   0.0,
}

PATROL_ARM_POSE = {
    'shoulder_joint':  -0.250000,
    'elbow_joint':      0.654000,
    'cam_stand_joint':  1.047000,
    'cam_box_joint':   -0.080000,
}

CAMERA_CONTROLLER_TOPIC = '/cam_stand_controller/joint_trajectory'
CAMERA_COMMAND_DURATION = 3.5
CAMERA_TOLERANCE = 0.02


def snap_to_cell_center(x, y, resolution, origin_x, origin_y):
    """Return the center of the map cell that contains (x, y)."""
    cx = origin_x + (math.floor((x - origin_x) / resolution) + 0.5) * resolution
    cy = origin_y + (math.floor((y - origin_y) / resolution) + 0.5) * resolution
    return cx, cy


class WaypointRecorder(Node):
    def __init__(self):
        super().__init__('waypoint_recorder')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.latest_arm_positions = {}
        self.map_info = None

        map_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, map_qos
        )

        self.joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

        self.arm_command_pub = self.create_publisher(
            JointTrajectory,
            CAMERA_CONTROLLER_TOPIC,
            10
        )

    def map_callback(self, msg):
        self.map_info = msg.info

    def snap(self, x, y):
        if self.map_info is None:
            raise RuntimeError('No /map message received yet')

        info = self.map_info
        q = info.origin.orientation

        if abs(q.x) > 1e-6 or abs(q.y) > 1e-6 or abs(q.z) > 1e-6:
            raise RuntimeError('Map origin is rotated; cell snapping is not supported')

        return snap_to_cell_center(
            x, y, info.resolution, info.origin.position.x, info.origin.position.y
        )

    def joint_state_callback(self, msg):
        for idx, name in enumerate(msg.name):
            if name in ARM_JOINT_LIMITS and idx < len(msg.position):
                self.latest_arm_positions[name] = float(msg.position[idx])

    def get_arm_positions(self, timeout_sec=3.0):
        start = time.monotonic()

        while time.monotonic() - start < timeout_sec:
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
                    f'{joint_name} must be between {low:.4f} rad ({math.degrees(low):.1f} deg) '
                    f'and {high:.4f} rad ({math.degrees(high):.1f} deg)'
                )

        start = time.monotonic()
        while (
            self.arm_command_pub.get_subscription_count() == 0
            and time.monotonic() - start < 3.0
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
        self.arm_command_pub.publish(trajectory)

        start = time.monotonic()
        while time.monotonic() - start < timeout_sec:
            if all(
                j in self.latest_arm_positions
                and abs(self.latest_arm_positions[j] - target_positions[j]) <= CAMERA_TOLERANCE
                for j in ARM_JOINT_NAMES
            ):
                return {j: self.latest_arm_positions[j] for j in ARM_JOINT_NAMES}
            time.sleep(0.05)

        unreached = {
            j: (target_positions[j], self.latest_arm_positions.get(j))
            for j in ARM_JOINT_NAMES
            if j not in self.latest_arm_positions
            or abs(self.latest_arm_positions[j] - target_positions[j]) > CAMERA_TOLERANCE
        }
        raise RuntimeError(
            f'Arm did not reach target within {timeout_sec:.1f} s: {unreached}'
        )

    def get_current_pose(self):
        if not self.tf_buffer.can_transform(
            'map',
            'base_footprint',
            rclpy.time.Time(),
            timeout=rclpy.duration.Duration(seconds=2.0)
        ):
            raise RuntimeError('TF map -> base_footprint is not available')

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


def main():
    rclpy.init()

    node = WaypointRecorder()

    spin_thread = threading.Thread(
        target=rclpy.spin,
        args=(node,),
        daemon=True
    )
    spin_thread.start()

    print('\nAMR-IX1 4-DOF Camera Arm Waypoint Recorder (0.0 rad = Stowed)')
    print('Frame: map -> base_footprint')
    print('Controlled joints & limits:')
    for j_name, low, high, label in ARM_JOINTS:
        print(
            f'  - {j_name:16s} ({label}): '
            f'[{math.degrees(low):6.1f}, {math.degrees(high):6.1f}] deg '
            f'([{low:.4f}, {high:.4f}] rad)'
        )
    print('\nShortcuts during joint input:')
    print('  p = move arm to open PATROL pose first')
    print('  s = move arm to STOWED (0.0 deg) pose')
    print('  q = quit at station-name prompt\n')

    try:
        while rclpy.ok():
            name = input('Station name: ').strip()

            if name.lower() == 'q':
                break

            if not name:
                print('Station name cannot be empty.\n')
                continue

            try:
                current_joints = node.get_arm_positions()
                print('\nCurrent arm joint angles:')
                for j_name, low, high, _ in ARM_JOINTS:
                    cur = current_joints[j_name]
                    print(
                        f'  {j_name:16s}: {math.degrees(cur):7.2f} deg ({cur:.6f} rad) '
                        f'[{math.degrees(low):.1f} .. {math.degrees(high):.1f} deg]'
                    )

                preset = input(
                    'Quick preset? [p = Patrol pose / s = Stowed 0 deg / ENTER = manual]: '
                ).strip().lower()
                if preset == 'p':
                    current_joints = node.set_arm_positions(PATROL_ARM_POSE)
                elif preset == 's':
                    current_joints = node.set_arm_positions(STOWED_ARM_POSE)

                target_joints = dict(current_joints)
                changed = False
                for j_name, low, high, _ in ARM_JOINTS:
                    text = input(
                        f'  {j_name} in degrees (blank = keep {math.degrees(current_joints[j_name]):.2f}): '
                    ).strip()
                    if text:
                        target_joints[j_name] = math.radians(float(text))
                        changed = True

                if changed:
                    actual_joints = node.set_arm_positions(target_joints)
                else:
                    actual_joints = current_joints

                dwell_text = input('  dwell time in seconds (blank = 2.0): ').strip()
                dwell_sec = float(dwell_text) if dwell_text else 2.0
                checks_text = input('  checks comma-sep (blank = leak,gas,thermal): ').strip()
                checks_list = [c.strip().lower() for c in checks_text.split(',') if c.strip()] if checks_text else ['leak', 'gas', 'thermal']

                raw_x, raw_y, yaw = node.get_current_pose()

                try:
                    x, y = node.snap(raw_x, raw_y)
                    shift_cm = math.hypot(x - raw_x, y - raw_y) * 100.0
                    snapped_note = f'snapped to cell center, moved {shift_cm:.1f} cm'
                except RuntimeError as exc:
                    x, y = raw_x, raw_y
                    snapped_note = f'NOT snapped: {exc}'
                    print(f'\nWARNING: {snapped_note}')

                print(f'\n{name}:')
                print(f'  raw x           = {raw_x:.6f}')
                print(f'  raw y           = {raw_y:.6f}')
                print(f'  x               = {x:.6f}   ({snapped_note})')
                print(f'  y               = {y:.6f}')
                print(f'  yaw             = {yaw:.6f} rad ({math.degrees(yaw):.2f} deg)')
                for j_name in ARM_JOINT_NAMES:
                    val = actual_joints[j_name]
                    print(f'  {j_name:15s} = {val:.6f} rad ({math.degrees(val):.2f} deg)')
                print(f'  dwell           = {dwell_sec:.2f} s')
                print(f'  checks          = {checks_list}')

                print('\nYAML (Schema v2):')
                print(f'  {name}:')
                print(f'    x: {x:.6f}    # raw {raw_x:.6f}')
                print(f'    y: {y:.6f}    # raw {raw_y:.6f}')
                print(f'    yaw: {yaw:.6f}')
                print('    arm:')
                print(f'      shoulder: {actual_joints["shoulder_joint"]:.6f}')
                print(f'      elbow: {actual_joints["elbow_joint"]:.6f}')
                print(f'      wrist: {actual_joints["cam_stand_joint"]:.6f}')
                print(f'    cam_box_angle: {actual_joints["cam_box_joint"]:.6f}')
                print(f'    dwell: {dwell_sec:.2f}')
                print()

            except ValueError as exc:
                print(f'Invalid joint angle: {exc}\n')
            except Exception as exc:
                print(f'Could not record waypoint: {exc}\n')

    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=1.0)


if __name__ == '__main__':
    main()
