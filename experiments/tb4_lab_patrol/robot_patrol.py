#!/usr/bin/env python3
"""Run an already marked route using Nav2 actions and local sensor evidence."""

import argparse
from collections import deque
from datetime import datetime
import json
import math
from pathlib import Path
import signal
import time

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped
from irobot_create_msgs.msg import DockStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty, Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from door_fusion import MODELS, classify, projection
from door_geometry import DoorResult, inspect, transform_points
from mission_report import Report, STATES
from patrol_config import Mission
from patrol_engine import execute
from person_detector import newest_rgbd_pair


# 这台的 OAK-D 按 ROMAN/Jetson 管线配置成未压缩全分辨率 RGB，主机侧只能交付 2–7 Hz、
# 落后 0.4–2.6 s 的画面，而人员守护要求 ≤0.9 s、门观察要求 RGB-D 同步 ≤0.17 s。
# 同一台相机的 320×320 预览流是 15 Hz、约 60 ms，时间戳与深度同源，因此巡检改用它。
RGB = "/oakd/rgb/preview/image_raw"
DEPTH = "/oakd/stereo/image_raw"
DEPTH_INFO = "/oakd/stereo/camera_info"


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def fresh_source(node, stamp, limit=1.5):
    age = node.get_clock().now().nanoseconds / 1e9 - stamp_seconds(stamp)
    return -0.15 <= age <= limit


class Robot(Node):
    def __init__(self, mission, directory):
        super().__init__("lab_robot_patrol")
        self.mission = mission
        self.report = Report(directory, self.broadcast)
        self.armed = self.interrupted = False
        self.goal = self.amcl = self.odom = self.dock = self.rgb = self.depth = self.info = self.guard = None
        self.rgb_frames, self.depth_frames = deque(maxlen=24), deque(maxlen=36)
        self.labels = {}
        self.bridge = CvBridge()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.navigation = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.camera_start = self.create_client(Trigger, "/oakd/start_camera")
        self.camera_stop = self.create_client(Trigger, "/oakd/stop_camera")
        self.camera_stage, self.camera_retry = 0, time.monotonic() + 10.0
        self.force_amcl = self.create_client(Empty, "/request_nomotion_update")
        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 5)
        self.arm_pub = self.create_publisher(Bool, "/lab_patrol/arm", 5)
        self.events = self.create_publisher(String, "/lab_patrol/events", 10)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = self.create_publisher(MarkerArray, "/lab_patrol/markers", retained)
        for typ, topic, field in (
            (Image, RGB, "rgb"), (Image, DEPTH, "depth"), (CameraInfo, DEPTH_INFO, "info"),
            (PoseWithCovarianceStamped, "/amcl_pose", "amcl"), (Odometry, "/odom", "odom"),
            (DockStatus, "/dock_status", "dock"), (String, "/lab_patrol/guard", "guard"),
        ):
            self.create_subscription(typ, topic, lambda msg, field=field: self.receive(field, msg), qos_profile_sensor_data)
        self.create_timer(0.10, self.send_arm)
        self.create_timer(1.0, self.update_stopped_pose)

    def update_stopped_pose(self):
        if not self.armed and self.force_amcl.service_is_ready():
            self.force_amcl.call_async(Empty.Request())

    def receive(self, field, data):
        if field == "guard":
            try:
                data = json.loads(data.data)["reason"]
            except (ValueError, KeyError, TypeError):
                return
        received = time.monotonic()
        if field in {"rgb", "depth"}:
            getattr(self, field + "_frames").append((stamp_seconds(data.header.stamp), data, received))
        setattr(self, field, (data, received))

    def broadcast(self, event):
        self.events.publish(String(data=json.dumps(event, ensure_ascii=False)))

    def spin(self, seconds=0.08):
        if self.interrupted or not rclpy.ok():
            raise RuntimeError("收到停止信号")
        rclpy.spin_once(self, timeout_sec=seconds)

    def value(self, field, limit=1.0):
        item = getattr(self, field)
        return item[0] if item and time.monotonic() - item[1] <= limit else None

    def send_arm(self):
        self.arm_pub.publish(Bool(data=self.armed and self.current_health() == "clear"))

    def set_armed(self, enabled):
        self.armed = enabled
        self.send_arm()

    def current_health(self):
        guard = self.value("guard", 0.45)
        if guard != "clear":
            return guard or "guard_stale"
        if self.value("rgb", 0.9) is None or self.value("depth", 1.1) is None:
            return "rgbd_stale"
        if self.value("odom", 0.65) is None:
            return "odometry_stale"
        location = self.value("amcl", 6.0)
        if location is None:
            return "localization_stale"
        covariance = location.pose.covariance
        if not all(-1e-12 <= covariance[i] < limit for i, limit in ((0, 0.30), (7, 0.30), (35, 0.26))):
            return "localization_uncertain"
        try:
            transform = self.buffer.lookup_transform("map", "base_link", Time())
            age = self.get_clock().now().nanoseconds / 1e9 - stamp_seconds(transform.header.stamp)
            if not -1.0 <= age <= 1.5:
                return "localization_tf_stale"
        except TransformException:
            return "localization_tf_missing"
        return "clear"

    def publish_initial_pose(self, start):
        x, y, yaw = start
        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = "map"
        initial.header.stamp = self.get_clock().now().to_msg()
        initial.pose.pose.position.x = x
        initial.pose.pose.position.y = y
        initial.pose.pose.orientation.z = math.sin(yaw / 2)
        initial.pose.pose.orientation.w = math.cos(yaw / 2)
        # Give the laser update room to correct the hand-marked starting position.
        initial.pose.covariance[0] = initial.pose.covariance[7] = 0.25 ** 2
        initial.pose.covariance[35] = math.radians(12) ** 2
        self.initial_pose_pub.publish(initial)
        return stamp_seconds(initial.header.stamp)

    def prepare(self, start):
        self.publish_markers()
        deadline = time.monotonic() + 58
        clear_since = None
        seeded_at = None
        while time.monotonic() < deadline:
            self.spin()
            dock = self.value("dock", 3)
            if dock is not None and dock.is_docked:
                raise RuntimeError("机器人仍在充电桩，巡检固定起点须在已标定的离桩停车位")
            self.recover_camera_if_needed()
            if dock is not None and self.current_health() == "person":
                paused_at = time.monotonic()
                self.wait_clear("START", "person")
                deadline += time.monotonic() - paused_at
                clear_since = None
                continue
            location = self.value("amcl", 6.0)
            if dock is not None and seeded_at is None and location is not None and self.initial_pose_pub.get_subscription_count():
                seeded_at = self.publish_initial_pose(start)
                continue
            if (dock is None or seeded_at is None or location is None
                    or stamp_seconds(location.header.stamp) <= seeded_at
                    or self.camera_stage != 0 or self.current_health() != "clear"
                    or not self.navigation.server_is_ready()):
                clear_since = None
                continue
            now = time.monotonic()
            clear_since = now if clear_since is None else clear_since
            if now - clear_since < 2.0:
                continue
            position = location.pose.pose.position
            if math.hypot(position.x - start[0], position.y - start[1]) > 0.55:
                raise RuntimeError("AMCL 位置与任务固定起点不一致")
            self.report.event("ready")
            return
        raise RuntimeError(f"启动自检超时：{self.current_health()}")

    def ensure_camera(self, now):
        """OAK-D 在 USB 链路出错后会停在 ROM 状态，只调 start_camera 无效（驱动回 Camera
        already running），必须先 stop 再 start 让它重新加载固件；实测这样 3-5 秒即可恢复。"""
        if self.camera_stage == 0 and now >= self.camera_retry and self.camera_stop.service_is_ready():
            self.camera_stop.call_async(Trigger.Request())
            self.camera_stage, self.camera_retry = 1, now + 4.0
        elif self.camera_stage == 1 and now >= self.camera_retry and self.camera_start.service_is_ready():
            self.camera_start.call_async(Trigger.Request())
            self.camera_stage, self.camera_retry = 0, now + 15.0
            self.report.event("camera_restart")

    def recover_camera_if_needed(self):
        if self.armed:
            return
        if self.camera_stage == 1 or self.value("rgb", 3.0) is None or self.value("depth", 3.0) is None:
            self.ensure_camera(time.monotonic())

    def await_future(self, future, seconds):
        deadline = time.monotonic() + seconds
        while not future.done() and time.monotonic() < deadline:
            self.spin()
        if not future.done():
            raise RuntimeError("Nav2 动作响应超时")
        return future.result()

    def cancel_goal(self):
        self.set_armed(False)
        if self.goal is None:
            return
        handle, result = self.goal
        if not result.done():
            self.await_future(handle.cancel_goal_async(), 4)
            self.await_future(result, 5)
        self.goal = None

    def wait_clear(self, name, reason):
        began = time.monotonic()
        is_person = reason in ("person", "confirming_clear")
        wait_reason = "person" if is_person else "sensor"
        self.report.event("person_wait" if is_person else "sensor_wait", waypoint=name, reason=reason)
        fault_since = None
        while True:
            self.spin()
            condition = self.current_health()
            if condition == "person":
                fault_since = None
            elif fault_since is None:
                fault_since = time.monotonic()
            elif time.monotonic() - fault_since >= 60:
                break
            if condition in {"base_hazard", "motion_channel_conflict"}:
                break
            odom = self.value("odom", 0.5)
            if odom is not None:
                twist = odom.twist.twist
                if abs(twist.linear.x) <= 0.025 and abs(twist.angular.z) <= 0.05:
                    self.recover_camera_if_needed()
            if condition == "clear" and self.camera_stage == 0:
                self.report.event("resumed", waypoint=name, wait_reason=wait_reason,
                                  duration_seconds=round(time.monotonic() - began, 3))
                return
        self.report.event("wait_failed", waypoint=name, wait_reason=wait_reason,
                          duration_seconds=round(time.monotonic() - began, 3), reason=self.current_health())
        raise RuntimeError(f"{name} 长时间无法安全继续：{self.current_health()}")

    def go(self, waypoint):
        self.report.event("depart", waypoint=waypoint.name)
        deadline = time.monotonic() + 180
        failed_attempts = 0
        while time.monotonic() < deadline:
            condition = self.current_health()
            if condition != "clear":
                paused_at = time.monotonic()
                self.wait_clear(waypoint.name, condition)
                deadline += time.monotonic() - paused_at
            pose = PoseStamped()
            pose.header.frame_id, pose.header.stamp = "map", self.get_clock().now().to_msg()
            x, y, yaw = waypoint.pose
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            request = NavigateToPose.Goal(pose=pose, behavior_tree=str(Path(__file__).parent / "patrol_nav.xml"))
            handle = self.await_future(self.navigation.send_goal_async(request), 6)
            if handle is None or not handle.accepted:
                self.report.event("nav_failed", waypoint=waypoint.name, reason="Nav2 拒绝目标")
                return False
            result = handle.get_result_async()
            self.goal = handle, result
            self.set_armed(True)
            while not result.done() and time.monotonic() < deadline:
                self.spin()
                if self.current_health() != "clear":
                    break
            self.set_armed(False)
            if result.done():
                self.goal = None
                status = result.result().status
                if status == GoalStatus.STATUS_SUCCEEDED:
                    self.report.event("arrived", waypoint=waypoint.name)
                    return True
                if status == GoalStatus.STATUS_CANCELED:
                    self.report.event("nav_canceled", waypoint=waypoint.name, reason="目标已取消，安全检查后重试")
                    continue
                failed_attempts += 1
                if failed_attempts >= 2:
                    self.report.event("nav_failed", waypoint=waypoint.name, reason="连续两次规划或导航失败")
                    return False
            else:
                self.cancel_goal()
        self.report.event("nav_failed", waypoint=waypoint.name, reason="路点导航超时")
        return False

    def sample(self):
        pair = newest_rgbd_pair(self.rgb_frames, self.depth_frames)
        info = self.value("info", 3.0)
        if pair is None or info is None:
            return None
        rgb, depth = pair
        if not all(fresh_source(self, image.header.stamp) for image in (rgb, depth)):
            return None
        if abs(stamp_seconds(rgb.header.stamp) - stamp_seconds(depth.header.stamp)) > 0.17:
            return None
        if not depth.header.frame_id or info.header.frame_id != depth.header.frame_id:
            return None
        if (info.width, info.height) != (depth.width, depth.height):
            return None
        return rgb, depth, info

    def inspect_sample(self, sample, door):
        rgb, depth, info = sample
        if depth.encoding not in {"16UC1", "32FC1", "mono16"}:
            return DoorResult("unknown", "OAK-D 深度编码不支持"), None, None
        transform = self.buffer.lookup_transform(depth.header.frame_id, "map", Time.from_msg(depth.header.stamp))
        (ax, ay), (bx, by) = door.jambs
        # Inset the labelled jambs to keep the frame and adjacent wall out of the test.
        ax, ay, bx, by = (ax + (bx - ax) * 0.08, ay + (by - ay) * 0.08,
                          bx - (bx - ax) * 0.08, by - (by - ay) * 0.08)
        # The forward OAK-D is low on the TB4. Observe the middle of the lower panel.
        corners = np.array([[ax, ay, 0.24], [bx, by, 0.24], [bx, by, 0.60], [ax, ay, 0.60]])
        optical = transform_points(corners, transform.transform)
        depth_m = self.bridge.imgmsg_to_cv2(depth, "passthrough").astype(np.float32)
        if depth.encoding in {"16UC1", "mono16"}:
            depth_m *= 0.001
        fx, fy, cx, cy = info.p[0], info.p[5], info.p[2], info.p[6]
        if not fx or not fy:
            fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        intrinsics = (fx, fy, cx, cy)
        target = projection(optical, intrinsics, (depth.width, depth.height), (rgb.width, rgb.height))
        return inspect(depth_m, intrinsics, optical), self.bridge.imgmsg_to_cv2(rgb, "bgr8"), target

    def wide_frames(self, door):
        """Subscribe only when stopped. Pair delayed full-width RGB with buffered depth."""
        frames = []
        images = deque(maxlen=2)
        started = self.get_clock().now().nanoseconds / 1e9
        sub = self.create_subscription(Image, "/oakd/rgb/image_raw", images.append, qos_profile_sensor_data)
        try:
            deadline = time.monotonic() + 4.5
            last = started
            while time.monotonic() < deadline and len(frames) < 3:
                self.spin(0.05)
                odom = self.value("odom", 0.5)
                if (self.current_health() != "clear" or odom is None
                        or abs(odom.twist.twist.linear.x) > 0.025 or abs(odom.twist.twist.angular.z) > 0.05):
                    return None
                info = self.value("info", 3.0)
                if not images or not self.depth_frames or info is None:
                    continue
                rgb = images.pop()
                stamp = stamp_seconds(rgb.header.stamp)
                if stamp-last < 0.17 or not fresh_source(self, rgb.header.stamp):
                    continue
                ts, depth, _ = min(self.depth_frames, key=lambda row: abs(stamp-row[0]))
                if (ts < started or abs(stamp-ts) > 0.17 or not fresh_source(self, depth.header.stamp)
                        or not rgb.header.frame_id or rgb.header.frame_id != depth.header.frame_id
                        or info.header.frame_id != depth.header.frame_id
                        or (info.width, info.height) != (depth.width, depth.height)
                        or abs(rgb.width/rgb.height-depth.width/depth.height) > 0.05):
                    continue
                try:
                    _, image, target = self.inspect_sample((rgb, depth, info), door)
                except (TransformException, CvBridgeError, ValueError, cv2.error):
                    continue
                if image is not None and target:
                    frames.append((image, target))
                    last = stamp
            return frames
        finally:
            self.destroy_subscription(sub)

    def observe(self, door, waypoint):
        self.set_armed(False)
        deadline = time.monotonic() + 10
        frames = deque(maxlen=3)
        previous, count, stamp = "unknown", 0, None
        outcome, evidence, metadata = DoorResult("unknown", "未收到有效且同步的 RGB-D 观察帧"), None, None
        while time.monotonic() < deadline:
            self.spin()
            odom = self.value("odom", 0.5)
            if odom is None or abs(odom.twist.twist.linear.x) > 0.025 or abs(odom.twist.twist.angular.z) > 0.05:
                frames.clear()
                previous, count = "unknown", 0
                continue
            if self.current_health() in {"person", "confirming_clear"}:
                self.wait_clear(waypoint, self.current_health())
                deadline = time.monotonic() + 10
                previous, count = "unknown", 0
                frames.clear()
                continue
            sample = self.sample()
            if sample is None or self.current_health() != "clear":
                continue
            image_stamp = stamp_seconds(sample[1].header.stamp)
            if stamp is not None and image_stamp - stamp < 0.17:
                continue
            if stamp is not None and image_stamp - stamp > 0.85:
                previous, count = "unknown", 0
                frames.clear()
            stamp = image_stamp
            try:
                outcome, evidence, target = self.inspect_sample(sample, door)
                if evidence is None:
                    frames.clear()
                else:
                    frames.append((evidence.copy(), target))
                metadata = sample
            except (TransformException, CvBridgeError, ValueError, cv2.error) as error:
                outcome = DoorResult("unknown", str(error))
                evidence, metadata = None, None
                frames.clear()
            count = count + 1 if outcome.state == previous and outcome.state != "unknown" else int(outcome.state != "unknown")
            previous = outcome.state
            if count >= 4:
                break

        state = outcome.state if count >= 4 else "unknown"
        detail = outcome.detail if count >= 4 or outcome.state == "unknown" else "连续帧结果未达到确认条件"
        if (self.current_health() != "clear" or metadata is None or
                not fresh_source(self, metadata[0].header.stamp)):
            frames.clear()
            state, detail = "unknown", "缺少新鲜且稳定的观察画面"
        source = "preview"
        if frames and (MODELS/"head.json").is_file():
            wide = self.wide_frames(door)
            if wide is None:
                frames.clear()
                state, detail = "unknown", "宽幅采集期间底盘或传感器状态变化"
            elif len(wide) >= 2:
                frames, source = wide, "wide"
                evidence = frames[-1][0]
        state, detail, fusion = classify(self, frames, state, detail)
        fusion["rgb_source"] = source
        result = dict(**fusion, state=state, detail=detail, waypoint=waypoint, depth_valid=round(outcome.valid, 3),
                      near=round(outcome.near, 3), far=round(outcome.far, 3))
        if evidence is not None and metadata is not None:
            rgb, depth, _ = metadata
            image = evidence.copy()
            if source == "preview" and outcome.corners and rgb.header.frame_id == depth.header.frame_id and abs(rgb.width / rgb.height - depth.width / depth.height) < 0.05:
                scale = np.array([rgb.width / depth.width, rgb.height / depth.height])
                outline = (np.array(outcome.corners) * scale).round().astype(np.int32)
                cv2.polylines(image, [outline], True, (50, 220, 120), 2)
            votes = fusion.get("rgb_votes", [])
            if votes and votes[-1]["matched"]:
                x,y,r,b = votes[-1]["box"]
                cv2.rectangle(image, (x,y), (r,b), (0,170,255), 2)
            cv2.putText(image, f"{door.name} {state.upper()}", (14, 28), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (50, 240, 120), 2, cv2.LINE_AA)
            path = self.report.directory / f"{door.name}-{len(self.report.events):04d}.jpg"
            if cv2.imwrite(str(path), image):
                result["evidence_file"] = path.name
        self.labels[door.name] = state
        self.report.event("door_result", door=door.name, **result)
        self.publish_markers()
        return result

    def publish_markers(self):
        markers = []
        colors = {"open": (0.05, 0.85, 0.42), "closed": (0.95, 0.33, 0.30),
                  "ajar": (1.0, 0.76, 0.1), "unknown": (0.55, 0.61, 0.7)}
        for index, door in enumerate(self.mission.doors.values()):
            state = self.labels.get(door.name, "unknown")
            red, green, blue = colors[state]
            line = Marker()
            line.header.frame_id = "map"
            line.ns, line.id, line.type, line.action = "lab_doors", 2 * index, Marker.LINE_STRIP, Marker.ADD
            line.pose.orientation.w = 1.0
            line.scale.x = 0.06
            line.color.r, line.color.g, line.color.b, line.color.a = red, green, blue, 1.0
            line.points = [Point(x=x, y=y, z=0.05) for x, y in door.jambs]
            text = Marker()
            text.header.frame_id = "map"
            text.ns, text.id, text.type, text.action = line.ns, line.id + 1, Marker.TEXT_VIEW_FACING, Marker.ADD
            text.pose.orientation.w, text.scale.z = 1.0, 0.22
            text.pose.position = Point(x=sum(p[0] for p in door.jambs) / 2,
                                       y=sum(p[1] for p in door.jambs) / 2, z=0.32)
            text.color = line.color
            text.text = f"{door.name} {STATES[state]}"
            markers.extend([line, text])
        self.marker_pub.publish(MarkerArray(markers=markers))

    def stop(self):
        interrupted, self.interrupted = self.interrupted, False
        try:
            self.cancel_goal()
            for _ in range(5):
                self.set_armed(False)
                rclpy.spin_once(self, timeout_sec=0.05)
        finally:
            self.interrupted = interrupted


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mission", type=Path)
    parser.add_argument("--reports", type=Path, default=Path(__file__).parent / "reports")
    args = parser.parse_args()
    mission = Mission.load(args.mission)
    directory = args.reports / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Robot(mission, directory)
    for kind in (signal.SIGTERM, signal.SIGINT):
        signal.signal(kind, lambda *_: setattr(node, "interrupted", True))
    try:
        summary = execute(mission, node, node.report)
        return 0 if summary["result"] == "complete" else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
