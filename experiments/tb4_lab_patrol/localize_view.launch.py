"""Start fixed-map localization without starting navigation controllers."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    root = Path(__file__).resolve().parent
    package = Path(get_package_share_directory("turtlebot4_navigation"))
    return LaunchDescription([
        DeclareLaunchArgument("map"),
        DeclareLaunchArgument("publish_lidar_tf", default_value="false"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(package / "launch/localization.launch.py")),
            launch_arguments={"map": LaunchConfiguration("map"),
                              "params": str(root / "config/localization.yaml"),
                              "use_sim_time": "false"}.items()),
        Node(package="tf2_ros", executable="static_transform_publisher", name="lab_editor_laser_tf",
             arguments=["--x", "-0.04", "--y", "0", "--z", "0.192915", "--yaw", "1.57079632679",
                        "--frame-id", "base_link", "--child-frame-id", "rplidar_link"],
             condition=IfCondition(LaunchConfiguration("publish_lidar_tf"))),
    ])
