"""Bringup for the AMR-IX1 outside Gazebo (real hardware or mock/fake ESP32).

Starts robot_state_publisher, ros2_control controller_manager, EKF
(odom -> base_footprint), laser_filters (/lidar -> /lidar_filtered),
twist_stamper (/cmd_vel_safe -> /diff_drive_controller/cmd_vel),
dashboard bridge (sim sensors OFF), vision_gateway, and optional
LiDAR/camera/Nav2 nodes.

Missing sensor driver packages or device nodes emit clear warnings
instead of crashing, so bringup can be tested on a laptop with the
fake ESP32.

    ros2 launch amr_ix1_bringup real_bringup.launch.py hardware:=mock
    ros2 launch amr_ix1_bringup real_bringup.launch.py hardware:=real
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _has_pkg(name: str) -> bool:
    try:
        get_package_share_directory(name)
        return True
    except PackageNotFoundError:
        return False


def generate_launch_description():
    pkg_description = get_package_share_directory('amr_ix1_description')
    pkg_bringup = get_package_share_directory('amr_ix1_bringup')
    pkg_nav = get_package_share_directory('amr_ix1_navigation')
    pkg_bridge = get_package_share_directory('amr_dashboard_bridge')
    pkg_vision = get_package_share_directory('amr_ix1_vision')

    urdf_file = os.path.join(pkg_description, 'urdf', 'amr_ix1.urdf.xacro')
    default_controllers = os.path.join(pkg_bringup, 'config', 'controllers_real.yaml')
    ekf_config = os.path.join(pkg_bringup, 'config', 'ekf.yaml')

    hardware = DeclareLaunchArgument(
        'hardware', default_value='mock',
        description='Hardware variant of the URDF: mock | real')
    controllers_file = DeclareLaunchArgument(
        'controllers_file', default_value=default_controllers,
        description='Controller manager parameters file')
    launch_bridge = DeclareLaunchArgument(
        'launch_bridge', default_value='true',
        description='Include amr_dashboard_bridge (sim sensors OFF)')
    launch_vision = DeclareLaunchArgument(
        'launch_vision', default_value='true',
        description='Include amr_ix1_vision vision_gateway')
    launch_nav = DeclareLaunchArgument(
        'launch_nav', default_value='false',
        description='Include Nav2 stack (AMCL on saved map, use_sim_time:=false)')
    launch_lidar = DeclareLaunchArgument(
        'launch_lidar', default_value='true',
        description='Start sllidar_ros2 for RPLIDAR C1 if installed and device exists')
    lidar_port = DeclareLaunchArgument(
        'lidar_port', default_value='/dev/rplidar',
        description='Serial device path for RPLIDAR C1')
    launch_camera = DeclareLaunchArgument(
        'launch_camera', default_value='true',
        description='Start v4l2_camera if installed and device exists')
    camera_device = DeclareLaunchArgument(
        'camera_device', default_value='/dev/video0',
        description='V4L2 device path for RGB camera')
    camera_compressed_topic = DeclareLaunchArgument(
        'camera_compressed_topic', default_value='/camera/image/compressed',
        description='Unified compressed RGB topic for sim and real parity')
    use_thermal = DeclareLaunchArgument(
        'use_thermal', default_value='false',
        description='Enable thermal hotspot rule in alert_node')
    launch_mission = DeclareLaunchArgument(
        'launch_mission', default_value='false',
        description='Launch inspection_mission node (use_sim_time:=false)')

    robot_description = ParameterValue(
        Command(['xacro ', urdf_file, ' hardware:=', LaunchConfiguration('hardware')]),
        value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
    )

    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        output='screen',
        parameters=[
            {'robot_description': robot_description},
            LaunchConfiguration('controllers_file'),
        ],
    )

    def spawner(name):
        return Node(
            package='controller_manager',
            executable='spawner',
            name=f'{name}_spawner',
            output='screen',
            arguments=[name, '--controller-manager', '/controller_manager',
                       '--controller-manager-timeout', '30'],
        )

    # E-stop gate outputs /cmd_vel_safe; twist_stamper forwards it to diff_drive_controller
    twist_stamper = Node(
        package='twist_stamper',
        executable='twist_stamper',
        name='twist_stamper',
        remappings=[
            ('cmd_vel_in', '/cmd_vel_safe'),
            ('cmd_vel_out', '/diff_drive_controller/cmd_vel'),
        ],
        parameters=[{'frame_id': 'base_footprint', 'use_sim_time': False}],
        output='screen',
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config, {'use_sim_time': False}],
    )

    laser_filter = Node(
        package='laser_filters',
        executable='scan_to_scan_filter_chain',
        name='scan_to_scan_filter_chain',
        output='screen',
        parameters=[
            os.path.join(pkg_nav, 'config', 'laser_filter.yaml'),
            {'use_sim_time': False},
        ],
        remappings=[
            ('scan', '/lidar'),
            ('scan_filtered', '/lidar_box_filtered'),
        ],
    )


    scan_mux = Node(
        package='amr_ix1_mission',
        executable='scan_mux',
        name='scan_mux',
        output='screen',
        parameters=[{'use_sim_time': False}],
    )

    bridge_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bridge, 'launch', 'bridge.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('launch_bridge')),
        launch_arguments={
            'use_sim_time': 'false',
            'use_sim_sensors': 'false',
            'use_thermal': LaunchConfiguration('use_thermal'),
        }.items(),
    )

    vision_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_vision, 'launch', 'vision.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('launch_vision')),
        launch_arguments={'use_sim_time': 'false'}.items(),
    )

    nav_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav, 'launch', 'navigation.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('launch_nav')),
        launch_arguments={'use_sim_time': 'false'}.items(),
    )

    mission_node = Node(
        package='amr_ix1_mission',
        executable='inspection_mission',
        name='inspection_mission',
        condition=IfCondition(LaunchConfiguration('launch_mission')),
        parameters=[{'use_sim_time': False}],
        output='screen',
    )

    actions = [
        hardware,
        controllers_file,
        launch_bridge,
        launch_vision,
        launch_nav,
        launch_lidar,
        lidar_port,
        launch_camera,
        camera_device,
        camera_compressed_topic,
        use_thermal,
        launch_mission,
        robot_state_publisher,
        controller_manager,
        ekf_node,
        twist_stamper,
        laser_filter,
        scan_mux,
        bridge_include,
        vision_include,
        nav_include,
        mission_node,
    ]

    jsb_spawner = spawner('joint_state_broadcaster')
    diff_spawner = spawner('diff_drive_controller')
    arm_spawner = spawner('cam_stand_controller')
    actions.extend([
        jsb_spawner,
        RegisterEventHandler(
            OnProcessExit(
                target_action=jsb_spawner,
                on_exit=[diff_spawner, arm_spawner],
            )
        ),
    ])

    # Optional RPLIDAR C1 (sllidar_ros2) — warn cleanly if missing
    if _has_pkg('sllidar_ros2'):
        actions.append(Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='sllidar_node',
            condition=IfCondition(LaunchConfiguration('launch_lidar')),
            parameters=[{
                'channel_type': 'serial',
                'serial_port': LaunchConfiguration('lidar_port'),
                'serial_baudrate': 460800,
                'frame_id': 'laser_Link',
                'inverted': False,
                'angle_compensate': True,
                'scan_mode': 'Standard',
            }],
            remappings=[('scan', '/lidar')],
            output='screen',
        ))
    else:
        actions.append(LogInfo(
            msg='[WARN] sllidar_ros2 is not installed — skipping RPLIDAR C1 driver (install on Pi 5).'
        ))

    # Optional RGB camera (v4l2_camera) — warn cleanly if missing
    if _has_pkg('v4l2_camera'):
        actions.append(Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            name='v4l2_camera_node',
            condition=IfCondition(LaunchConfiguration('launch_camera')),
            parameters=[{
                'video_device': LaunchConfiguration('camera_device'),
                'camera_frame_id': 'camera_Link',
                'image_size': [1280, 720],
            }],
            remappings=[
                ('image_raw', '/camera/image'),
                ('image_raw/compressed', LaunchConfiguration('camera_compressed_topic')),
            ],
            output='screen',
        ))
    else:
        actions.append(LogInfo(
            msg='[WARN] v4l2_camera is not installed — skipping RGB camera driver (install on Pi 5).'
        ))

    return LaunchDescription(actions)
