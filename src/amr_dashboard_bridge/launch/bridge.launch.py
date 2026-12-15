import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("amr_dashboard_bridge")
    bridge_params = os.path.join(pkg_share, "config", "bridge_params.yaml")
    sim_params = os.path.join(pkg_share, "config", "sim_sensors.yaml")

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use /clock simulation time (true for Gazebo or rosbag playback)",
    )
    use_sim_sensors_arg = DeclareLaunchArgument(
        "use_sim_sensors",
        default_value="true",
        description="Launch gas_sim_node and battery_sim_node (false when using real ESP32 hardware)",
    )
    use_thermal_arg = DeclareLaunchArgument(
        "use_thermal",
        default_value="true",
        description="Enable thermal hotspot alert rule (true in Gazebo sim, false on RGB-only mock/real)",
    )
    waypoints_file_arg = DeclareLaunchArgument(
        "waypoints_file",
        default_value="inspection_waypoints_cell_centers.yaml",
        description="Waypoints YAML filename or full path for telemetry_node",
    )

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_sim_sensors = LaunchConfiguration("use_sim_sensors")
    use_thermal = LaunchConfiguration("use_thermal")
    waypoints_file = LaunchConfiguration("waypoints_file")

    telemetry_node = Node(
        package="amr_dashboard_bridge",
        executable="telemetry_node",
        name="amr_telemetry_bridge",
        output="screen",
        parameters=[bridge_params, {"use_sim_time": use_sim_time, "waypoints_file": waypoints_file}],
    )

    gas_sim_node = Node(
        package="amr_dashboard_bridge",
        executable="gas_sim_node",
        name="gas_sim_node",
        output="screen",
        condition=IfCondition(use_sim_sensors),
        parameters=[sim_params, {"use_sim_time": use_sim_time}],
    )

    battery_sim_node = Node(
        package="amr_dashboard_bridge",
        executable="battery_sim_node",
        name="battery_sim_node",
        output="screen",
        condition=IfCondition(use_sim_sensors),
        parameters=[sim_params, {"use_sim_time": use_sim_time}],
    )

    estop_gate_node = Node(
        package="amr_dashboard_bridge",
        executable="estop_gate_node",
        name="amr_estop_gate",
        output="screen",
        parameters=[{"use_sim_time": False}],
    )

    alert_node = Node(
        package="amr_dashboard_bridge",
        executable="alert_node",
        name="amr_alert_node",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time, "use_thermal": use_thermal}],
    )

    command_node = Node(
        package="amr_dashboard_bridge",
        executable="command_node",
        name="amr_command_node",
        output="screen",
        parameters=[{"use_sim_time": False}],
    )

    return LaunchDescription(
        [
            use_sim_time_arg,
            use_sim_sensors_arg,
            use_thermal_arg,
        waypoints_file_arg,
            telemetry_node,
            gas_sim_node,
            battery_sim_node,
            estop_gate_node,
            alert_node,
            command_node,
        ]
    )
