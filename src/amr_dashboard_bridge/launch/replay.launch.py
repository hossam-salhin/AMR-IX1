import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("amr_dashboard_bridge")
    bridge_launch = os.path.join(pkg_share, "launch", "bridge.launch.py")

    bag_path_arg = DeclareLaunchArgument(
        "bag_path",
        default_value="",
        description="Optional path to rosbag2 directory to play automatically with --clock",
    )
    loop_bag_arg = DeclareLaunchArgument(
        "loop",
        default_value="true",
        description="Loop rosbag playback when bag_path is provided",
    )
    use_sim_sensors_arg = DeclareLaunchArgument(
        "use_sim_sensors",
        default_value="true",
        description="Launch simulated CH4 and battery nodes",
    )
    video_width_arg = DeclareLaunchArgument("video_width", default_value="640")
    video_height_arg = DeclareLaunchArgument("video_height", default_value="480")
    video_quality_arg = DeclareLaunchArgument("video_quality", default_value="70")

    bag_path = LaunchConfiguration("bag_path")
    loop = LaunchConfiguration("loop")
    use_sim_sensors = LaunchConfiguration("use_sim_sensors")
    video_width = LaunchConfiguration("video_width")
    video_height = LaunchConfiguration("video_height")
    video_quality = LaunchConfiguration("video_quality")

    bridge_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(bridge_launch),
        launch_arguments={
            "use_sim_time": "true",
            "use_sim_sensors": use_sim_sensors,
            "use_thermal": "false",
        }.items(),
    )

    video_server_node = Node(
        package="web_video_server",
        executable="web_video_server",
        name="web_video_server",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "default_stream_type": "mjpeg",
                "width": video_width,
                "height": video_height,
                "quality": video_quality,
            }
        ],
    )

    bag_play_loop = ExecuteProcess(
        cmd=["ros2", "bag", "play", bag_path, "--clock", "--loop"],
        output="screen",
        condition=IfCondition(
            PythonExpression(["'", bag_path, "' != '' and '", loop, "' == 'true'"])
        ),
    )

    bag_play_once = ExecuteProcess(
        cmd=["ros2", "bag", "play", bag_path, "--clock"],
        output="screen",
        condition=IfCondition(
            PythonExpression(["'", bag_path, "' != '' and '", loop, "' != 'true'"])
        ),
    )

    return LaunchDescription(
        [
            bag_path_arg,
            loop_bag_arg,
            use_sim_sensors_arg,
            video_width_arg,
            video_height_arg,
            video_quality_arg,
            bridge_include,
            video_server_node,
            bag_play_loop,
            bag_play_once,
        ]
    )
