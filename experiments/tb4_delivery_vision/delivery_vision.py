#!/usr/bin/env python3
"""Run the official 416x416 YOLOX-Nano ONNX release on a ROS 2 RGB stream."""

import argparse
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose


ROOT = Path(__file__).resolve().parent
INPUT_SIZE = 416


class YoloXNano:
    def __init__(self, model, labels_file, threshold):
        self.labels = labels_file.read_text(encoding="utf-8").splitlines()
        if len(self.labels) != 80 or not all(self.labels):
            raise ValueError("YOLOX-Nano needs its 80 COCO labels in training order")
        self.net = cv2.dnn.readNetFromONNX(str(model))
        self.threshold = threshold
        grids, strides = [], []
        for stride in (8, 16, 32):
            coords = np.arange(INPUT_SIZE // stride, dtype=np.float32)
            x, y = np.meshgrid(coords, coords)
            grids.append(np.column_stack((x.ravel(), y.ravel())))
            strides.append(np.full((x.size, 1), stride, dtype=np.float32))
        self.grid = np.concatenate(grids)
        self.stride = np.concatenate(strides)

    def detect(self, image):
        height, width = image.shape[:2]
        scale = INPUT_SIZE / max(height, width)
        fitted_width = max(1, int(width * scale))
        fitted_height = max(1, int(height * scale))
        padded = np.full((INPUT_SIZE, INPUT_SIZE, 3), 114, dtype=np.uint8)
        padded[:fitted_height, :fitted_width] = cv2.resize(image, (fitted_width, fitted_height))
        self.net.setInput(cv2.dnn.blobFromImage(padded))
        output = self.net.forward()
        if output.shape != (1, len(self.grid), len(self.labels) + 5):
            raise ValueError(f"Expected the raw YOLOX-Nano output, got {output.shape}")
        output = output[0]
        class_indices = output[:, 5:].argmax(axis=1)
        scores = output[:, 4] * output[np.arange(len(output)), class_indices + 5]
        selected = np.flatnonzero(scores > self.threshold)
        if not selected.size:
            return []

        centers = (output[selected, :2] + self.grid[selected]) * self.stride[selected] / scale
        sizes = np.exp(output[selected, 2:4]) * self.stride[selected] / scale
        upper_left = np.clip(centers - sizes / 2, (0, 0), (width, height))
        lower_right = np.clip(centers + sizes / 2, (0, 0), (width, height))
        valid = np.all(lower_right > upper_left, axis=1)
        xywh = np.column_stack((upper_left, lower_right - upper_left))[valid]
        selected = selected[valid]
        if not selected.size:
            return []

        keep = cv2.dnn.NMSBoxes(xywh.tolist(), scores[selected].tolist(), self.threshold, 0.45)
        return [
            {
                "label": self.labels[class_indices[selected[index]]],
                "score": float(scores[selected[index]]),
                "xywh": xywh[index].tolist(),
            }
            for index in np.asarray(keep, dtype=np.intp).ravel()
        ]


class DeliveryVision(Node):
    def __init__(self, model, options):
        super().__init__("tb4_delivery_vision")
        self.model = model
        self.bridge = CvBridge()
        self.latest_image = None
        self.frames = 0
        self.last_frame_time = time.monotonic()
        self.publisher = self.create_publisher(Detection2DArray, "/delivery_vision/detections", 5)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.image_subscription = self.create_subscription(Image, options.camera, self.receive, qos)
        self.processing_timer = self.create_timer(1 / options.rate, self.process)
        self.get_logger().info(f"Waiting for RGB frames on {options.camera}")

    def receive(self, message):
        self.latest_image = message
        self.last_frame_time = time.monotonic()

    def process(self):
        message = self.latest_image
        self.latest_image = None
        if message is None:
            if time.monotonic() - self.last_frame_time > 5:
                self.get_logger().warning("No RGB frames received", throttle_duration_sec=5.0)
            return

        try:
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        except CvBridgeError as error:
            self.get_logger().error(str(error), throttle_duration_sec=5.0)
            return

        start = time.monotonic()
        objects = self.model.detect(image)
        detections = Detection2DArray(header=message.header)
        for obj in objects:
            x, y, width, height = obj["xywh"]
            detection = Detection2D(header=message.header)
            detection.bbox.center.position.x = x + width / 2
            detection.bbox.center.position.y = y + height / 2
            detection.bbox.size_x = width
            detection.bbox.size_y = height
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = obj["label"]
            hypothesis.hypothesis.score = obj["score"]
            detection.results.append(hypothesis)
            detections.detections.append(detection)
        self.publisher.publish(detections)
        self.frames += 1
        if self.frames == 1 or self.frames % 10 == 0:
            elapsed_ms = (time.monotonic() - start) * 1000
            self.get_logger().info(
                f"Frame {self.frames} ({message.width}x{message.height}): "
                f"{len(objects)} detections in {elapsed_ms:.0f} ms"
            )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=ROOT / "yolox_nano.onnx")
    parser.add_argument("--labels", type=Path, default=ROOT / "coco.names")
    parser.add_argument("--camera", default="/oakd/rgb/image_raw")
    parser.add_argument("--rate", type=float, default=2.0)
    parser.add_argument("--confidence", type=float, default=0.35)
    parser.add_argument("--image", type=Path, help="Infer a local image and print detections as JSON")
    parser.add_argument("--max-frames", type=int, default=0, help="Stop after this many live frames")
    parser.add_argument("--timeout", type=float, default=0.0, help="Stop a live check after this many seconds")
    options = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if not 0 < options.confidence < 1 or not 0 < options.rate <= 30:
        parser.error("--confidence must be between 0 and 1 and --rate between 0 and 30")
    if options.max_frames < 0 or not np.isfinite(options.timeout) or options.timeout < 0:
        parser.error("--max-frames and --timeout must be nonnegative")

    cv2.setNumThreads(2)
    model = YoloXNano(options.model, options.labels, options.confidence)
    if options.image is not None:
        image = cv2.imread(str(options.image))
        if image is None:
            parser.error(f"Cannot read {options.image}")
        start = time.monotonic()
        detections = model.detect(image)
        print(json.dumps({"inference_ms": round((time.monotonic() - start) * 1000), "detections": detections}))
        return 0

    rclpy.init()
    node = DeliveryVision(model, options)
    start = time.monotonic()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if options.max_frames and node.frames >= options.max_frames:
                return 0
            if options.timeout and time.monotonic() - start >= options.timeout:
                node.get_logger().error(f"Stopped after processing {node.frames} frames")
                return 1
    except KeyboardInterrupt:
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
