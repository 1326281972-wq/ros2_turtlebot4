#!/usr/bin/env python3
"""Read live TB4 sensors and run local perception without publishing velocity."""

import argparse
import json
from pathlib import Path
import time

import cv2
from cv_bridge import CvBridge, CvBridgeError
from irobot_create_msgs.msg import DockStatus, HazardDetectionVector, StopStatus
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from person_detector import PersonDetector
from robot_patrol import DEPTH, DEPTH_INFO, RGB, stamp_seconds


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--start-camera", action="store_true")
    parser.add_argument("--require-undocked", action="store_true")
    parser.add_argument("--lidar-tf-only", action="store_true")
    parser.add_argument("--lidar-wait-seconds", type=float, default=7.0)
    parser.add_argument("--person-sample", type=Path)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node("lab_patrol_read_only_probe")
    cv2.setNumThreads(2)
    bridge = CvBridge()
    detector = None if args.require_undocked or args.lidar_tf_only else PersonDetector(Path(__file__).parent / "models")
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    data = {}
    topics = {
        RGB: Image, DEPTH: Image, DEPTH_INFO: CameraInfo, "/scan": LaserScan, "/odom": Odometry,
        "/dock_status": DockStatus, "/hazard_detection": HazardDetectionVector,
        "/status/hazard_detection": HazardDetectionVector, "/stop_status": StopStatus,
        "/status/stop_status": StopStatus,
    }
    subs = [node.create_subscription(typ, topic, lambda msg, topic=topic: data.update({topic: msg}), qos_profile_sensor_data)
            for topic, typ in topics.items()]
    camera = node.create_client(Trigger, "/oakd/start_camera")
    future, sample_stamp, model_times = None, None, []
    model_people, compatible, minimum_delta = 0, False, float("inf")
    wait_seconds = 7 if args.require_undocked else 27
    if args.lidar_tf_only:
        wait_seconds = args.lidar_wait_seconds
    deadline = time.monotonic() + wait_seconds
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            dock = data.get("/dock_status")
            if args.lidar_tf_only:
                scan = data.get("/scan")
                if scan and buffer.can_transform("base_link", scan.header.frame_id, rclpy.time.Time()):
                    return 0
                continue
            if args.require_undocked:
                if dock is not None:
                    print(json.dumps({"is_docked": dock.is_docked}), flush=True)
                    return int(dock.is_docked)
                continue
            if args.start_camera and RGB not in data and future is None and camera.service_is_ready():
                future = camera.call_async(Trigger.Request())
            if not all(topic in data for topic in (RGB, DEPTH, DEPTH_INFO)):
                continue
            rgb, depth, info = (data[topic] for topic in (RGB, DEPTH, DEPTH_INFO))
            delta = abs(stamp_seconds(rgb.header.stamp) - stamp_seconds(depth.header.stamp))
            minimum_delta = min(minimum_delta, delta)
            compatible = (rgb.header.frame_id == depth.header.frame_id == info.header.frame_id
                          and (depth.width, depth.height) == (info.width, info.height) and depth.encoding == "16UC1")
            stamp = stamp_seconds(rgb.header.stamp)
            if stamp != sample_stamp and len(model_times) < 8:
                sample_stamp = stamp
                began = time.monotonic()
                try:
                    result = detector.detect(bridge.imgmsg_to_cv2(rgb, "bgr8"), 0.4)
                except (CvBridgeError, cv2.error):
                    continue
                model_times.append(round(time.monotonic() - began, 4))
                model_people += len(result)
            if compatible and minimum_delta <= 0.17 and len(model_times) >= 8 and all(t in data for t in ("/scan", "/odom", "/dock_status")):
                break

        if args.lidar_tf_only:
            scan = data.get("/scan")
            if scan is None:
                return 2
            if scan.header.frame_id != "rplidar_link":
                print(f"已收到激光帧，但缺少 {scan.header.frame_id} 到 base_link 的坐标变换", flush=True)
                return 3
            return 1
        if args.require_undocked:
            print("未收到接桩状态", flush=True)
            return 1
        dock = data.get("/dock_status")
        rgb, depth = data.get(RGB), data.get(DEPTH)
        odom = data.get("/odom")
        base_to_camera = base_to_scan = False
        if rgb is not None:
            try:
                buffer.lookup_transform("base_link", rgb.header.frame_id, rclpy.time.Time())
                base_to_camera = True
            except TransformException:
                pass
        if "/scan" in data:
            try:
                buffer.lookup_transform("base_link", data["/scan"].header.frame_id, rclpy.time.Time())
                base_to_scan = True
            except TransformException:
                pass
        details = {"topics_receiving_frames": sorted(data), "is_docked": dock.is_docked if dock else None,
                   "rgb": [rgb.width, rgb.height] if rgb else None, "depth": [depth.width, depth.height] if depth else None,
                   "registered_depth": compatible, "min_rgb_depth_delta_seconds": round(minimum_delta, 4) if rgb and depth else None,
                   "base_to_camera_tf": base_to_camera, "base_to_scan_tf": base_to_scan,
                   "scan_frame": data["/scan"].header.frame_id if "/scan" in data else None,
                   "person_forward_seconds": model_times,
                   "person_boxes_live_total": model_people,
                   "motion_publishers": [p.node_name for p in node.get_publishers_info_by_topic("/cmd_vel")],
                   "laser_frames": bool(data.get("/scan")),
                   "base_twist": [odom.twist.twist.linear.x, odom.twist.twist.angular.z] if odom else None}
        if args.person_sample:
            frame = cv2.imread(str(args.person_sample))
            if frame is None:
                raise ValueError("无法读取人员样例图")
            details["person_boxes_reference"] = detector.detect(frame, 0.4)
        print(json.dumps(details, ensure_ascii=False, indent=2, allow_nan=False), flush=True)
        return 0 if compatible and minimum_delta <= 0.17 and len(model_times) >= 8 and base_to_camera else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
