"""Dedicated Nav2 wiring. All route velocity outputs reach a single safety gate."""

from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from patrol_config import Mission


def build(context):
    mission_path = LaunchConfiguration("mission").perform(context)
    motion_output = LaunchConfiguration("motion_output").perform(context)
    if motion_output not in {"/cmd_vel", "/lab_patrol/probe_output"}:
        raise ValueError("Invalid motion output topic")
    mission = Mission.load(mission_path)
    person_backend = LaunchConfiguration("person_backend").perform(context)
    nav = str(ROOT / "config/nav2.yaml")
    localization = str(ROOT / "config/localization.yaml")
    x, y, yaw = mission.start
    odom_relay = ("odom", "/lab_patrol/odom_reliable")
    processes = [
        Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
             parameters=[localization, {"yaml_filename": str(mission.grid.path)}]),
        Node(package="nav2_amcl", executable="amcl", name="amcl", output="screen",
             parameters=[localization, {"set_initial_pose": True, "always_reset_initial_pose": True,
                                        "initial_pose.x": x, "initial_pose.y": y, "initial_pose.yaw": yaw}]),
        Node(package="nav2_controller", executable="controller_server", name="controller_server", output="screen",
             parameters=[nav], remappings=[("cmd_vel", "/lab_patrol/nav_raw"), ("/local_costmap/scan", "/scan"), odom_relay]),
        Node(package="nav2_planner", executable="planner_server", name="planner_server", output="screen",
             parameters=[nav], remappings=[("/global_costmap/scan", "/scan")]),
        Node(package="nav2_smoother", executable="smoother_server", name="smoother_server", output="screen", parameters=[nav]),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server", output="screen",
             parameters=[nav], remappings=[("cmd_vel", "/lab_patrol/nav_raw"), odom_relay]),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator", output="screen",
             parameters=[nav, {"default_nav_to_pose_bt_xml": str(ROOT / "patrol_nav.xml")}], remappings=[odom_relay]),
        Node(package="nav2_velocity_smoother", executable="velocity_smoother", name="velocity_smoother", output="screen",
             parameters=[nav], remappings=[("cmd_vel", "/lab_patrol/nav_raw"), ("cmd_vel_smoothed", "/lab_patrol/nav_cmd"), odom_relay]),
        Node(package="nav2_collision_monitor", executable="collision_monitor", name="lab_collision_monitor", output="screen",
             parameters=[str(ROOT / "config/collision.yaml"), {"cmd_vel_out_topic": motion_output}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lab_patrol_lifecycle", output="screen",
             parameters=[{"autostart": True, "bond_timeout": 4.0,
                          "node_names": ["map_server", "amcl", "controller_server", "planner_server", "smoother_server",
                                         "behavior_server", "bt_navigator",
                                         "velocity_smoother", "lab_collision_monitor"]}]),
        ExecuteProcess(cmd=[sys.executable, str(ROOT / "person_detector.py"), "--ros-args",
                            "-p", f"backend:={person_backend}"], output="screen"),
        ExecuteProcess(cmd=[sys.executable, str(ROOT / "velocity_gate.py"), "--ros-args", "-p",
                            f"base_output:={motion_output}"], output="screen"),
    ]
    if LaunchConfiguration("publish_lidar_tf").perform(context) == "true":
        # Standard TB4 URDF: shell offset 0.0942 m and LiDAR mount 0.098715 m.
        processes.insert(0, Node(package="tf2_ros", executable="static_transform_publisher",
                                name="lab_patrol_laser_tf", output="screen",
                                arguments=["--x", "-0.04", "--y", "0", "--z", "0.192915", "--yaw", "1.57079632679",
                                           "--frame-id", "base_link", "--child-frame-id", "rplidar_link"]))
    return processes


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("mission"),
                              DeclareLaunchArgument("motion_output", default_value="/lab_patrol/probe_output"),
                              DeclareLaunchArgument("publish_lidar_tf", default_value="false"),
                              # CPU 后端在 Nav2 满载时单帧要 0.8–2.3 s（实测发布延迟 1.4–2.6 s），
                              # 会把守护拖成 stale；改用 OAK-D 板载 VPU 出框，距离仍由深度在本地估算。
                              DeclareLaunchArgument("person_backend", default_value="camera", choices=["camera", "cpu"]),
                              OpaqueFunction(function=build)])
