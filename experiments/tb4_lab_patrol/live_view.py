#!/usr/bin/env python3
"""Read ROS telemetry in a subprocess so the Qt editor stays responsive."""

import argparse
import base64
from hashlib import sha256
import json
import math
import select
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from std_srvs.srv import Empty, Trigger
from tf2_ros import Buffer, TransformException, TransformListener


def emit(**fields):
    print(json.dumps(fields), flush=True)


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class PoseFeed:
    def __init__(self, node, allow_initial_pose):
        self.node = node
        self.map = None
        self.amcl = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_sub = node.create_subscription(OccupancyGrid, "/map", self.update_map, qos)
        self.amcl_sub = node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.update_amcl, 10)
        self.commands = allow_initial_pose
        if self.commands:
            self.initial = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 5)
            self.nomotion = node.create_client(Empty, "/request_nomotion_update")
            self.update = None
            self.seeded = False
        node.create_timer(0.2, self.publish)
        if self.commands:
            node.create_timer(1.0, self.update_stationary_pose)

    def update_map(self, msg):
        p = msg.info.origin.position
        self.map = [msg.info.width, msg.info.height, msg.info.resolution, p.x, p.y,
                    yaw(msg.info.origin.orientation), sha256(msg.data.tobytes()).hexdigest()]
        self.frame = msg.header.frame_id

    def update_amcl(self, msg):
        self.amcl = msg

    def update_stationary_pose(self):
        if self.seeded and self.nomotion.service_is_ready() and (self.update is None or self.update.done()):
            self.update = self.nomotion.call_async(Empty.Request())

    def publish(self):
        if self.commands and select.select([sys.stdin], [], [], 0)[0]:
            line = sys.stdin.readline()
            if line:
                x, y, heading = json.loads(line)
                if self.initial.get_subscription_count():
                    initial = PoseWithCovarianceStamped()
                    initial.header.frame_id = "map"
                    initial.pose.pose.position.x, initial.pose.pose.position.y = x, y
                    initial.pose.pose.orientation.z = math.sin(heading / 2)
                    initial.pose.pose.orientation.w = math.cos(heading / 2)
                    initial.pose.covariance[0] = initial.pose.covariance[7] = .25 ** 2
                    initial.pose.covariance[35] = math.radians(12) ** 2
                    self.initial.publish(initial)
                    self.seeded = True
                else:
                    emit(status="定位节点尚未就绪，请稍后重新标定")
            else:
                self.commands = False
        if self.map is None or not self.node.get_publishers_info_by_topic("/map"):
            return
        try:
            tf = self.buffer.lookup_transform(self.frame, "base_link", Time())
        except TransformException:
            return
        now = self.node.get_clock().now()
        age = (now - Time.from_msg(tf.header.stamp)).nanoseconds / 1e9
        if not -2 <= age <= 1.5:
            return
        amcl_active = bool(self.node.get_publishers_info_by_topic("/amcl_pose"))
        localized = not amcl_active
        if amcl_active and self.amcl is not None:
            age = (now - Time.from_msg(self.amcl.header.stamp)).nanoseconds / 1e9
            cov = self.amcl.pose.covariance
            localized = (-2 <= age <= 3 and all(-1e-12 <= cov[i] < limit
                         for i, limit in ((0, .30), (7, .30), (35, .26))))
        t = tf.transform.translation
        emit(pose=[t.x, t.y, yaw(tf.transform.rotation)], map=self.map, localized=localized)


def camera_feed(node):
    import cv2
    from cv_bridge import CvBridge, CvBridgeError
    from sensor_msgs.msg import Image

    bridge = CvBridge()
    latest = None
    last_frame = time.monotonic()
    requested = False
    start = node.create_client(Trigger, "/oakd/start_camera")

    def receive(msg):
        nonlocal latest, last_frame
        latest = msg
        last_frame = time.monotonic()

    def publish():
        nonlocal latest, requested
        if latest is None:
            if not requested and time.monotonic() - last_frame > 3 and start.service_is_ready():
                requested = True
                start.call_async(Trigger.Request())
            return
        frame, latest = latest, None
        age = (node.get_clock().now() - Time.from_msg(frame.header.stamp)).nanoseconds / 1e9
        if not -.15 <= age <= 1.5:
            return
        try:
            ok, encoded = cv2.imencode(".jpg", bridge.imgmsg_to_cv2(frame, "bgr8"),
                                       [cv2.IMWRITE_JPEG_QUALITY, 75])
            if ok:
                emit(image=base64.b64encode(encoded).decode("ascii"))
        except (CvBridgeError, cv2.error):
            return

    sub = node.create_subscription(Image, "/oakd/rgb/preview/image_raw", receive, qos_profile_sensor_data)
    node.create_timer(.33, publish)
    return sub


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("pose", "initialpose", "camera"))
    mode = parser.parse_args().mode
    rclpy.init(args=[])
    node = rclpy.create_node("lab_editor_camera" if mode == "camera" else "lab_editor_pose")
    feed = camera_feed(node) if mode == "camera" else PoseFeed(node, mode == "initialpose")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException, BrokenPipeError):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
