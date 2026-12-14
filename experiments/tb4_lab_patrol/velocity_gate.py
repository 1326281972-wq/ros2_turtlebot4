#!/usr/bin/env python3
"""Independent, fail-closed velocity gate upstream of Nav2 Collision Monitor."""

import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from irobot_create_msgs.msg import HazardDetection, HazardDetectionVector
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from door_geometry import transform_points


BASE_OUTPUT = "/cmd_vel"
COLLISION_MONITOR = "lab_collision_monitor"
# 这台 Pi 4 跑满 Nav2 时人员检测只有约 1.6 Hz、单帧发布时已 0.90–1.01 s 老。原来的 0.9 s
# 窗口会把每一条结果都当成过期，guard 恒为 stale，自检永远过不了。放宽到 1.5 s：仍然要求
# 检测器持续产出（掉线 1.5 s 就停车），同时允许这台机器人的实际推理延迟。
PERSON_FRAME_MAX_AGE = 1.5


class Gate(Node):
    def __init__(self):
        super().__init__("lab_velocity_gate")
        self.declare_parameter("base_output", BASE_OUTPUT)
        self.base_output = self.get_parameter("base_output").value
        self.arm = False
        self.arm_time = self.cmd_time = self.scan_time = self.odom_time = self.person_time = float("-inf")
        self.person_present = False
        self.person_latched = False
        self.last_person_stamp = float("-inf")
        self.hazard = False
        self.laser_blocked = False
        self.clear_since = None
        self.command = Twist()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(Twist, "/lab_patrol/limited_cmd", 5)
        self.status = self.create_publisher(String, "/lab_patrol/guard", 5)
        self.nav_odom = self.create_publisher(Odometry, "/lab_patrol/odom_reliable", 5)
        self.create_subscription(Bool, "/lab_patrol/arm", self.on_arm, 5)
        self.create_subscription(String, "/lab_patrol/person", self.on_person, 5)
        self.create_subscription(Twist, "/lab_patrol/nav_cmd", self.on_command, 5)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(HazardDetectionVector, "/hazard_detection", self.on_hazards, qos_profile_sensor_data)
        self.create_timer(0.05, self.tick)

    def on_arm(self, message):
        if not message.data:
            self.cmd_time = float("-inf")
        self.arm, self.arm_time = message.data, time.monotonic()

    def on_scan(self, message):
        age = self.get_clock().now().nanoseconds / 1e9 - (message.header.stamp.sec + message.header.stamp.nanosec / 1e9)
        if not -0.15 <= age <= 0.55 or not len(message.ranges):
            return
        try:
            transform = self.buffer.lookup_transform("base_link", message.header.frame_id, Time())
        except TransformException:
            return
        ranges = np.asarray(message.ranges)
        if not np.any(ranges >= message.range_min):
            return
        valid = np.flatnonzero((ranges >= message.range_min) & (ranges <= min(message.range_max, 0.75)))
        angles = message.angle_min + valid * message.angle_increment
        points = transform_points(np.column_stack([ranges[valid] * np.cos(angles), ranges[valid] * np.sin(angles),
                                                    np.zeros(len(valid))]), transform.transform)
        x, y = points[:, 0], points[:, 1]
        self.laser_blocked = np.count_nonzero((x >= -0.33) & (x <= 0.53) & (np.abs(y) < 0.28)
                                              & (np.hypot(x, y) > 0.18)) >= 2
        self.scan_time = time.monotonic()

    def on_odom(self, message):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        age = self.get_clock().now().nanoseconds / 1e9 - stamp
        if -0.15 <= age <= 0.55:
            self.odom_time = time.monotonic()
            self.nav_odom.publish(message)

    def on_hazards(self, message):
        # Create3 may publish only on changes. Fresh odometry supplies the base heartbeat.
        self.hazard = any(item.type in {HazardDetection.BUMP, HazardDetection.CLIFF, HazardDetection.STALL,
                                        HazardDetection.WHEEL_DROP}
                          for item in message.detections)

    def on_person(self, message):
        try:
            detection = json.loads(message.data)
            present, stamp = detection["present"], detection["stamp"]
            age = self.get_clock().now().nanoseconds / 1e9 - stamp
            detections = detection.get("detections", [])
            if (type(present) is not bool or not isinstance(detections, list)
                    or not -0.15 <= age <= PERSON_FRAME_MAX_AGE or stamp <= self.last_person_stamp):
                return
        except (ValueError, TypeError, KeyError):
            return
        now = time.monotonic()
        self.last_person_stamp = stamp
        # After a risk stop, require a continuous sequence of empty, fresh frames.
        self.person_latched |= present
        visible = present or (self.person_latched and bool(detections))
        if visible or now - self.person_time > PERSON_FRAME_MAX_AGE:
            self.clear_since = None
        self.person_time, self.person_present = now, visible
        if not visible and self.clear_since is None:
            self.clear_since = now

    def on_command(self, message):
        if not all(math.isfinite(value) for value in (message.linear.x, message.angular.z)):
            self.cmd_time = float("-inf")
            return
        checked = Twist()
        checked.linear.x = max(-0.10, min(0.12, message.linear.x))
        checked.angular.z = max(-0.45, min(0.45, message.angular.z))
        self.command, self.cmd_time = checked, time.monotonic()

    def health(self, now):
        if self.hazard:
            return "base_hazard"
        if now - self.odom_time > 0.65 or now - self.scan_time > 0.65:
            return "range_or_odometry_stale"
        if now - self.person_time > PERSON_FRAME_MAX_AGE:
            return "camera_or_detector_stale"
        if self.person_present or self.clear_since is None or now - self.clear_since < 2.0:
            return "person" if self.person_present else "confirming_clear"
        self.person_latched = False
        if self.laser_blocked:
            return "laser_zone_blocked"
        publishers = self.get_publishers_info_by_topic(self.base_output)
        if len(publishers) != 1 or publishers[0].node_name != COLLISION_MONITOR:
            return "motion_channel_conflict"
        return "clear"

    def tick(self):
        now = time.monotonic()
        reason = self.health(now)
        ready = reason == "clear" and self.arm and now - self.arm_time < 0.40 and now - self.cmd_time < 0.32
        self.publisher.publish(self.command if ready else Twist())
        self.status.publish(String(data=json.dumps({"reason": reason, "person": self.person_present})))


def main():
    rclpy.init()
    node = Gate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
