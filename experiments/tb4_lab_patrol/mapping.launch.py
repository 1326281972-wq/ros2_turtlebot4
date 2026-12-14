"""Keep SLAM and its visualizer under one ROS launch service."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from pathlib import Path


def generate_launch_description():
    navigation = Path(get_package_share_directory("turtlebot4_navigation")) / "launch" / "slam.launch.py"
    visualizer = Path(get_package_share_directory("turtlebot4_viz")) / "launch" / "view_robot.launch.py"
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(navigation)),
                                 launch_arguments={"sync": "true"}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(visualizer)),
                                 launch_arguments={"description": "true", "model": "standard"}.items()),
    ])
