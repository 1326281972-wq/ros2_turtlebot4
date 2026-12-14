from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    namespace = "delivery_vision_probe"
    config = Path(__file__).with_name("camera-probe.yaml")
    camera = ComposableNode(
        package="depthai_ros_driver",
        plugin="depthai_ros_driver::Camera",
        name="oakd",
        namespace=namespace,
        parameters=[str(config)],
    )
    return LaunchDescription([
        ComposableNodeContainer(
            name="oakd_container",
            namespace=namespace,
            package="rclcpp_components",
            executable="component_container",
            composable_node_descriptions=[camera],
            output="screen",
        )
    ])
