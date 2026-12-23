import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # ── Package paths ──────────────────────────────────────────
    pkg_description = get_package_share_directory('amr_ix1_description')
    pkg_gazebo      = get_package_share_directory('amr_ix1_gazebo')
    pkg_ros_gz_sim  = get_package_share_directory('ros_gz_sim')
    pkg_thermal     = get_package_share_directory('amr_ix1_thermal')
    pkg_navigation  = get_package_share_directory('amr_ix1_navigation')

    # ── Resource paths ─────────────────────────────────────────
    ros2_share_dir    = os.path.dirname(pkg_description)
    gazebo_worlds_dir = os.path.join(pkg_gazebo, 'worlds')
    gazebo_models_dir = os.path.join(pkg_gazebo, 'models')

    # ── File paths ─────────────────────────────────────────────
    urdf_file        = os.path.join(pkg_description, 'urdf', 'amr_ix1.urdf.xacro')
    world_file       = os.path.join(pkg_gazebo, 'worlds', 'inspection_world.sdf')
    controllers_file = os.path.join(pkg_gazebo, 'config', 'controllers.yaml')
    rviz_config      = os.path.join(pkg_description, 'rviz', 'amr_ix1.rviz')

    # ── Launch arguments ───────────────────────────────────────
    use_sim_time = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use simulation clock'
    )

    # ── Robot description ──────────────────────────────────────
    robot_description = ParameterValue(
        Command(['xacro ', urdf_file]),
        value_type=str
    )

    # ── Environment — only what is necessary ──────────────────
    existing_ign_path = os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')
    ign_paths = [ros2_share_dir, gazebo_worlds_dir, gazebo_models_dir]
    if existing_ign_path:
        ign_paths.append(existing_ign_path)

    set_ign_resource_path = SetEnvironmentVariable(
        name='IGN_GAZEBO_RESOURCE_PATH',
        value=':'.join(ign_paths)
    )

    # ── Nodes ──────────────────────────────────────────────────

    # 1. Ignition Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_file}'}.items(),
    )

    # 2. Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }]
    )

    # 3. Spawn robot
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_amr_ix1',
        output='screen',
        arguments=[
            '-name', 'amr_ix1',
            '-topic', 'robot_description',
            '-x', '33.4893',
            '-y', '2.6104',
            '-z', '0.40',
            '-Y', '1.5707963',
        ]
    )

    # 4. ROS-Gazebo Bridge
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            '/lidar@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            '/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model',
            '/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
            '/camera/image@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
            '/thermal/image@sensor_msgs/msg/Image[ignition.msgs.Image',
        ]
    )

    # 5. Joint State Broadcaster
    joint_state_broadcaster = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                name='joint_state_broadcaster_spawner',
                output='screen',
                arguments=['joint_state_broadcaster'],
            )
        ]
    )

    # 6. Diff Drive Controller
    diff_drive_controller = TimerAction(
        period=7.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                name='diff_drive_controller_spawner',
                output='screen',
                arguments=['diff_drive_controller'],
            )
        ]
    )

    # 7. Camera Stand Position Controller
    cam_stand_controller = TimerAction(
        period=8.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                name='cam_stand_controller_spawner',
                output='screen',
                arguments=['cam_stand_controller'],
            )
        ]
    )

    # 8. Thermal Visualizer
    thermal_visualizer = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                pkg_thermal,
                'launch',
                'thermal_visualizer.launch.py'
            )
        )
    )

    # 9. RViz
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]
    )

    laser_filter = Node(
        package='laser_filters',
        executable='scan_to_scan_filter_chain',
        name='scan_to_scan_filter_chain',
        output='screen',
        parameters=[
            os.path.join(
                pkg_navigation,
                'config',
                'laser_filter.yaml'
            ),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
        remappings=[
            ('scan', '/lidar'),
            ('scan_filtered', '/lidar_box_filtered'),
        ],
    )

    twist_stamper = Node(
        package='twist_stamper',
        executable='twist_stamper',
        name='twist_stamper',
        remappings=[
            ('cmd_vel_in', '/cmd_vel'),
            ('cmd_vel_out', '/diff_drive_controller/cmd_vel'),
        ],
        parameters=[{'frame_id': 'base_footprint'}],
        output='screen',
    )

    # Prepare Gazebo active map for Dashboard (2D & 3D) — portable across machines/users
    workspace_root = os.path.abspath(os.path.join(pkg_gazebo, '..', '..', '..', '..'))
    nav_src_dir = os.path.join(workspace_root, 'src', 'amr_ix1_navigation')

    prepare_script = os.path.join(nav_src_dir, 'scripts', 'prepare_dashboard_map.py')
    if not os.path.isfile(prepare_script):
        prepare_script = os.path.join(pkg_navigation, 'scripts', 'prepare_dashboard_map.py')

    gazebo_map_yaml = os.path.join(nav_src_dir, 'maps', 'Main_AMR_IX1_map.yaml')
    if not os.path.isfile(gazebo_map_yaml):
        gazebo_map_yaml = os.path.join(pkg_navigation, 'maps', 'Main_AMR_IX1_map.yaml')

    dashboard_assets_dir = os.path.join(workspace_root, 'dashboard', 'node-red', 'assets')
    nodered_public_dir = os.path.expanduser('~/.node-red/public')

    prepare_map_cmd = ExecuteProcess(
        cmd=[
            'python3',
            prepare_script,
            '--map-yaml',
            gazebo_map_yaml,
            '--assets-dir',
            dashboard_assets_dir,
            '--public-dir',
            nodered_public_dir,
        ],
        output='screen',
    )


    scan_mux = Node(
        package='amr_ix1_mission',
        executable='scan_mux',
        name='scan_mux',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        prepare_map_cmd,
        set_ign_resource_path,
        use_sim_time,
        robot_state_publisher,
        gazebo,
        spawn_robot,
        bridge,
        joint_state_broadcaster,
        diff_drive_controller,
        cam_stand_controller,
        thermal_visualizer,
        rviz,
        twist_stamper,
        laser_filter,
        scan_mux,
    ])