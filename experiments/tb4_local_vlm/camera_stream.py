#!/usr/bin/env python3
"""Stream preview JPEGs from the robot's local ROS 2 graph over SSH stdout."""

import argparse
import os
import select
import struct
import sys
import time

import cv2
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


class CameraStream(Node):
    def __init__(self, topic):
        super().__init__("tb4_vlm_camera_stream")
        self.bridge = CvBridge()
        self.last_frame = float("-inf")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscription = self.create_subscription(Image, topic, self.send, qos)

    def send(self, message):
        now = time.monotonic()
        if now - self.last_frame < 0.25:
            return
        self.last_frame = now
        try:
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
            height, width = image.shape[:2]
            if max(width, height) > 768:
                scale = 768 / max(width, height)
                image = cv2.resize(image, (max(1, round(scale * width)), max(1, round(scale * height))),
                                   interpolation=cv2.INTER_AREA)
            ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 82])
        except (CvBridgeError, cv2.error) as error:
            self.get_logger().warning(str(error), throttle_duration_sec=5.0)
            return
        if ok:
            sys.stdout.buffer.write(struct.pack("!I", jpeg.nbytes))
            sys.stdout.buffer.write(jpeg.tobytes())
            sys.stdout.buffer.flush()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/oakd/rgb/image_raw")
    args = parser.parse_args()
    cv2.setNumThreads(1)
    rclpy.init()
    node = CameraStream(args.topic)
    try:
        while rclpy.ok():
            if select.select([sys.stdin], [], [], 0)[0] and not os.read(sys.stdin.fileno(), 1024):
                return
            rclpy.spin_once(node, timeout_sec=0.12)
    except (BrokenPipeError, KeyboardInterrupt):
        return
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
