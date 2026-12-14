#!/usr/bin/env python3
"""Offline MobileNet-SSD person detection using current OAK-D RGB frames."""

from collections import deque
import json
import math
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray


PERSON_CLASS = 15  # VOC class index for the upstream MobileNet-SSD.
DEPTH_TOPIC = "/oakd/stereo/image_raw"
OAK_DETECTIONS = "/oakd/nn/detections"
OAK_MODEL_SIZE = (300, 300)


def stamp_seconds(frame):
    stamp = frame.header.stamp
    return stamp.sec + stamp.nanosec / 1e9


def newest_rgbd_pair(rgb_frames, depth_frames, after=float("-inf")):
    now = time.monotonic()
    live_depth = [(stamp, frame) for stamp, frame, received in depth_frames if now - received <= 1.3]
    if not live_depth:
        return None
    for stamp, rgb, received in reversed(rgb_frames):
        if stamp <= after or now - received > 1.3:
            continue
        depth_stamp, depth = min(live_depth, key=lambda item: abs(item[0] - stamp))
        if abs(depth_stamp - stamp) <= 0.16 and depth.header.frame_id == rgb.header.frame_id:
            return rgb, depth
    return None


def estimate_clearance(depth, rgb_size, box, metres_per_unit, front_offset, camera=None):
    """Project the center-cropped OAK preview box onto the aligned depth image."""
    h, w = depth.shape
    rgb_w, rgb_h = rgb_size
    aspect = rgb_w / rgb_h
    crop_w, crop_h = min(w, h * aspect), min(h, w / aspect)
    x, y = (w - crop_w) / 2, (h - crop_h) / 2
    left, top, right, bottom = box
    dx, dy = right - left, bottom - top
    u0, u1 = (round(x + crop_w * (left + f * dx)) for f in (0.25, 0.75))
    v0, v1 = (round(y + crop_h * (top + f * dy)) for f in (0.20, 0.68))
    roi = depth[v0:v1, u0:u1] * metres_per_unit
    mask = np.isfinite(roi) & (roi >= 0.12) & (roi <= 7.0)
    if camera is not None:
        # Project depth samples into the forward corridor, including footprint padding.
        fx, cx = camera.k[0], camera.k[2]
        lateral = (np.arange(u0, u1) - cx) * roi / fx
        mask &= np.abs(lateral) <= 0.22
    valid = roi[mask]
    if valid.size < max(24, roi.size * 0.35):
        return None
    # A lower quantile resists the farther background in a detection box.
    return max(0.0, float(np.quantile(valid, 0.20)) - front_offset)


def camera_detections(frame, threshold):
    width, height = OAK_MODEL_SIZE
    matches = []
    for detection in frame.detections:
        scores = [result.hypothesis.score for result in detection.results
                  if result.hypothesis.class_id in (str(PERSON_CLASS), "person")]
        if not scores or max(scores) < threshold:
            continue
        box = detection.bbox
        center = getattr(box.center, "position", box.center)
        x, y = center.x, center.y
        w, h = box.size_x / 2, box.size_y / 2
        coords = ((x - w) / width, (y - h) / height, (x + w) / width, (y + h) / height)
        if not all(math.isfinite(value) for value in coords) or min(w, h) <= 0:
            raise ValueError("invalid person bounding box from OAK-D")
        matches.append(dict(score=float(max(scores)), box=np.clip(coords, 0, 1).tolist()))
    return matches


class PersonDetector:
    def __init__(self, path):
        self.net = cv2.dnn.readNetFromCaffe(str(path / "deploy.prototxt"),
                                           str(path / "mobilenet_iter_73000.caffemodel"))

    def detect(self, frame, threshold):
        # MobileNet-SSD 是全卷积网络，输入尺寸可变；这台 Pi 4 跑 300×300 时单帧要 0.19–0.47 s，
        # 巡检自检要求端到端 ≤0.9 s，224×224 约快 1.7 倍，而 320×320 预览里人像足够大，召回不受影响。
        self.net.setInput(cv2.dnn.blobFromImage(frame, 1.0 / 127.5, (224, 224), (127.5,) * 3, swapRB=False))
        detections = self.net.forward().reshape(-1, 7)
        matches = detections[(detections[:, 1] == PERSON_CLASS) & (detections[:, 2] >= threshold)]
        return [dict(score=float(item[2]), box=np.clip(item[3:7], 0, 1).tolist()) for item in matches]


class PersonNode(Node):
    def __init__(self):
        super().__init__("lab_person_detector")
        # 与 robot_patrol.RGB 一致：全分辨率 RGB 在这台机器人上交付太慢，守护会一直判 stale。
        self.declare_parameter("rgb_topic", "/oakd/rgb/preview/image_raw")
        self.declare_parameter("threshold", 0.40)
        self.declare_parameter("person_stop_metres", 0.20)
        # Camera is 0.0596 m behind base_link; configured base radius is 0.20 m.
        self.declare_parameter("camera_to_front_metres", 0.26)
        self.declare_parameter("backend", "cpu")
        backend = self.get_parameter("backend").value
        if backend == "camera":
            self.model = None
            self.create_subscription(Detection2DArray, OAK_DETECTIONS, self.receive, qos_profile_sensor_data)
        elif backend == "cpu":
            self.model = PersonDetector(Path(__file__).resolve().parent / "models")
            self.create_subscription(Image, self.get_parameter("rgb_topic").value, self.receive, qos_profile_sensor_data)
        else:
            raise ValueError(f"unsupported person detector backend: {backend}")
        self.get_logger().info(f"MobileNet-SSD backend: {backend}")
        self.bridge = CvBridge()
        self.input_frames = deque(maxlen=24)
        self.last_input_stamp = float("-inf")
        self.depth_frames = deque(maxlen=36)
        self.camera = None
        self.create_subscription(CameraInfo, "/oakd/stereo/camera_info", self.receive_info, qos_profile_sensor_data)
        self.publisher = self.create_publisher(String, "/lab_patrol/person", 5)
        self.create_subscription(Image, DEPTH_TOPIC, self.receive_depth, qos_profile_sensor_data)
        self.create_timer(0.16, self.infer)
        self.stats = {"frames": 0, "drops": 0, "published": 0, "infer": 0.0, "recv_age": 0.0, "pub_age": 0.0}
        self.create_timer(5.0, self.report)

    def report(self):
        # 机载诊断：巡检自检依赖本节点的发布节奏，留下 5 秒统计便于定位掉帧/推理过慢。
        stats, self.stats = self.stats, {"frames": 0, "drops": 0, "published": 0, "infer": 0.0,
                                         "recv_age": 0.0, "pub_age": 0.0}
        self.get_logger().info(
            f"person 5s: frames={stats['frames']} drops={stats['drops']} published={stats['published']} "
            f"infer={stats['infer']:.3f}s recv_age={stats['recv_age']:.3f}s pub_age={stats['pub_age']:.3f}s")

    def receive(self, frame):
        self.input_frames.append((stamp_seconds(frame), frame, time.monotonic()))

    def receive_info(self, info):
        self.camera = info

    def receive_depth(self, frame):
        self.depth_frames.append((stamp_seconds(frame), frame, time.monotonic()))

    def add_distances(self, image_size, depth, matches):
        if not matches or not depth.header.frame_id or depth.encoding not in {"16UC1", "32FC1"}:
            return
        array = self.bridge.imgmsg_to_cv2(depth, "passthrough")
        factor = 0.001 if depth.encoding == "16UC1" else 1.0
        offset = self.get_parameter("camera_to_front_metres").value
        for item in matches:
            item["clearance_m"] = estimate_clearance(array, image_size, item["box"], factor, offset, self.camera)

    def infer(self):
        pair = newest_rgbd_pair(self.input_frames, self.depth_frames, self.last_input_stamp)
        if pair is None:
            return
        frame, depth = pair
        camera = self.camera
        if (camera is None or camera.header.frame_id != depth.header.frame_id
                or (camera.width, camera.height) != (depth.width, depth.height)
                or not math.isfinite(camera.k[0]) or camera.k[0] <= 0
                or not 0 <= camera.k[2] < depth.width or depth.encoding not in {"16UC1", "32FC1"}):
            return
        self.last_input_stamp = stamp_seconds(frame)
        age = self.get_clock().now().nanoseconds / 1e9 - self.last_input_stamp
        self.stats["frames"] += 1
        self.stats["recv_age"] = age
        if not -0.15 <= age <= 1.2:
            self.stats["drops"] += 1
            return
        try:
            started = time.monotonic()
            threshold = self.get_parameter("threshold").value
            if self.model is None:
                matches = camera_detections(frame, threshold)
                # VPU 的框是整幅 RGB 归一化坐标（拉伸到 300×300），不是预览的方形裁切；
                # 传深度尺寸让 estimate_clearance 按整幅映射，否则 ROI 会采到画面外。
                image_size = (depth.width, depth.height)
            else:
                image = self.bridge.imgmsg_to_cv2(frame, "bgr8")
                matches = self.model.detect(image, threshold)
                image_size = (frame.width, frame.height)
            self.add_distances(image_size, depth, matches)
        except (CvBridgeError, cv2.error, ValueError) as error:
            self.get_logger().error(str(error), throttle_duration_sec=3)
            return
        self.stats["infer"] = time.monotonic() - started
        stamp = frame.header.stamp
        stop = self.get_parameter("person_stop_metres").value
        collision_risk = any(item.get("clearance_m") is not None
                             and item["clearance_m"] <= stop + 1e-9 for item in matches)
        self.publisher.publish(String(data=json.dumps({"present": collision_risk, "detections": matches,
                                                       "stamp": stamp.sec + stamp.nanosec / 1e9,
                                                       "inference_seconds": time.monotonic() - started})))
        self.stats["published"] += 1
        self.stats["pub_age"] = self.get_clock().now().nanoseconds / 1e9 - (stamp.sec + stamp.nanosec / 1e9)


def main():
    # CPU 后端要吃到 320×320→224×224 的推理；单线程在满载时会把发布周期拖到 1 s 以上，
    # 两个线程实测约 0.13 s（空载）/0.4 s（Nav2 满载），守护 1.5 s 窗口有足够余量。
    cv2.setNumThreads(2)
    rclpy.init()
    node = PersonNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
