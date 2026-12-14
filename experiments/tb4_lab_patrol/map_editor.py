#!/usr/bin/env python3
"""Select a real map and draw a complete robot patrol without publishing navigation goals."""

import argparse
import base64
from hashlib import sha256
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import signal
import shutil
import sys
import time
from tempfile import TemporaryDirectory

from PyQt5.QtCore import QPointF, QProcess, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPen, QPixmap
from PyQt5.QtWidgets import (QApplication, QComboBox, QDialog, QFileDialog, QFrame, QHBoxLayout, QLabel, QListWidget,
                             QPlainTextEdit, QPushButton, QSizePolicy, QVBoxLayout, QWidget)
import numpy as np
import yaml

from patrol_config import GridMap, Mission, save_plan


ROOT = Path(__file__).resolve().parent
DEFAULT_MAP = ROOT.parent / "tb4_slam/maps/example.yaml"
DEFAULT_MISSION = ROOT / "tasks/active.yaml"
ROS_ENV = ROOT.parent / "tb4_nav2_lab/env.sh"
POSE_MAX_AGE = 1.6
SSH = ["-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
       "-o", "ConnectTimeout=5", "-o", "ServerAliveInterval=5",
       "-o", "ServerAliveCountMax=2", os.environ.get("TB4_HOST", "ubuntu@tb4.local")]


def map_signature(grid):
    spec = yaml.safe_load(grid.path.read_bytes())
    probability = grid.image / 255 if spec.get("negate") else 1 - grid.image / 255
    occupancy = np.full(grid.image.shape, -1, dtype=np.int8)
    occupancy[grid.free] = 0
    occupancy[probability > spec["occupied_thresh"]] = 100
    height, width = grid.image.shape
    return [width, height, grid.resolution, *grid.origin, sha256(occupancy[::-1].tobytes()).hexdigest()]


def label(text, name=""):
    widget = QLabel(text)
    widget.setObjectName(name)
    return widget


def button(text, handler):
    widget = QPushButton(text)
    widget.clicked.connect(handler)
    return widget


class MapCanvas(QWidget):
    def __init__(self, editor):
        super().__init__()
        self.editor = editor
        self.setMinimumSize(410, 380)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setCursor(Qt.CrossCursor)

    def box(self):
        height, width = self.editor.grid.image.shape
        scale = min((self.width() - 24) / width, (self.height() - 24) / height)
        return (self.width() - width * scale) / 2, (self.height() - height * scale) / 2, scale

    def at(self, point):
        left, top, scale = self.box()
        u, v = self.editor.grid.world_to_pixel(*point[:2])
        return QPointF(left + u * scale, top + v * scale)

    def mousePressEvent(self, event):
        if event.button() != Qt.LeftButton:
            return
        left, top, scale = self.box()
        point = self.editor.grid.pixel_to_world((event.x() - left) / scale, (event.y() - top) / scale)
        if self.editor.grid.contains(point):
            self.editor.mark(point)

    def paintEvent(self, _event):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor("#121923"))
        left, top, scale = self.box()
        raster = self.editor.raster
        bounds = QRectF(left, top, raster.width() * scale, raster.height() * scale)
        p.drawImage(bounds, raster)
        p.setRenderHint(QPainter.Antialiasing)
        spec = self.editor.spec
        route = [(row["pose"], row["id"], "#006a71") for row in spec["route"]]
        if spec.get("start"):
            route.insert(0, (spec["start"], "起点", "#1556b4"))
        if spec.get("finish"):
            route.append((spec["finish"], "终点", "#1556b4"))
        p.setPen(QPen(QColor("#347888"), 2, Qt.DashLine))
        for first, second in zip(route, route[1:]):
            p.drawLine(self.at(first[0]), self.at(second[0]))
        for pose, name, color in route:
            self.draw_pose(p, pose, name, color)
        for name, door in spec["doors"].items():
            if "a" in door and "b" in door:
                state = self.editor.door_status.get(name, "")
                color = {"open": "#13804b", "closed": "#bf332d", "ajar": "#b67b0f", "unknown": "#6f7d8a"}
                labels = {"open": "开", "closed": "关", "ajar": "半开", "unknown": "待确认"}
                p.setPen(QPen(QColor(color.get(state, "#b94716")), 4))
                a, b = self.at(door["a"]), self.at(door["b"])
                p.drawLine(a, b)
                p.drawText((a + b) / 2 + QPointF(8, -6), f"{name} {labels.get(state, '')}")
            if "alternate" in door:
                self.draw_pose(p, door["alternate"], name + "备", "#8050ae")
        pose = self.editor.current_pose()
        if pose:
            self.draw_pose(p, pose, "TB4", "#a50362")
        if self.editor.anchor:
            p.setPen(QPen(QColor("#e49719"), 3))
            p.drawEllipse(self.at(self.editor.anchor), 6, 6)

    def draw_pose(self, painter, pose, text, color):
        x, y, yaw = pose
        begin = self.at(pose)
        end = self.at((x + 0.34 * math.cos(yaw), y + 0.34 * math.sin(yaw)))
        painter.setPen(QPen(QColor(color), 3))
        painter.setBrush(QColor(color))
        painter.drawEllipse(begin, 4.5, 4.5)
        painter.drawLine(begin, end)
        painter.drawText(begin + QPointF(8, -7), text)


class Editor(QWidget):
    def __init__(self, path):
        super().__init__()
        self.setWindowTitle("TB4 实验室巡检")
        self.resize(1160, 725)
        self.grid = GridMap.load(path)
        self.raster = self.image()
        self.map_key = map_signature(self.grid)
        self.live_pose = None
        self.camera_frame = None
        self.camera_seen = 0.0
        self.telemetry_buffers = {}
        self.seed_mode = False
        self.localization_map = None
        self.start_after_localization = False
        self.spec = {"doors": {}, "route": []}
        self.undo_stack = []
        self.anchor = None
        self.saved = None
        self.door_status = {}
        self.job_buffer = b""
        self.pending_map = None
        self.mapping_stopping = False
        self.mapping = QProcess(self)
        self.job = QProcess(self)
        self.mapping_timer = QTimer(self, singleShot=True)
        self.mapping_timer.timeout.connect(self.terminate_mapping)
        self.mapping.readyReadStandardOutput.connect(lambda: self.read_process(self.mapping))
        self.mapping.readyReadStandardError.connect(lambda: self.read_process(self.mapping, True))
        self.mapping.started.connect(self.mapping_started)
        self.mapping.finished.connect(self.mapping_finished)
        self.mapping.errorOccurred.connect(self.mapping_error)
        self.job.readyReadStandardOutput.connect(lambda: self.read_process(self.job))
        self.job.readyReadStandardError.connect(lambda: self.read_process(self.job, True))
        self.job.finished.connect(self.job_done)
        self.job.errorOccurred.connect(self.job_error)
        self.setStyleSheet("""
            QWidget { background:#f4f6f8; color:#172737; }
            QFrame#panel { border:1px solid #d7dfe5; border-radius:10px; background:white; }
            QPushButton,QComboBox { background:white; border:1px solid #bfcdd9; border-radius:6px; padding:7px 10px; }
            QPushButton:hover { background:#e9f3f6; } QPushButton:disabled { color:#7b8893; }
            QPushButton#run { background:#006c68; color:white; font-weight:700; border:0; }
            QLabel#title { font-size:25px; font-weight:700; } QLabel#hint { color:#385a70; }
            QListWidget,QPlainTextEdit { background:white; border:1px solid #d7dfe5; border-radius:6px; }
        """)
        self.local_pose = self.telemetry_process(self.on_pose)
        self.remote_pose = self.telemetry_process(self.on_pose)
        self.remote_pose.started.connect(lambda: self.send_remote_script(self.remote_pose))
        self.camera_process = self.telemetry_process(self.on_camera)
        self.localization = QProcess(self)
        self.localization.finished.connect(self.localization_finished)
        self.localization.errorOccurred.connect(self.localization_error)
        self.localization.readyReadStandardError.connect(lambda: self.read_process(self.localization, True))
        self.localization.readyReadStandardOutput.connect(lambda: self.read_process(self.localization))
        self.ui()
        self.refresh()
        self.health_timer = QTimer(self)
        self.health_timer.timeout.connect(self.refresh_live)
        self.health_timer.start(250)
        self.start_local_feed()

    def image(self):
        h, w = self.grid.image.shape
        return QImage(self.grid.image.data, w, h, self.grid.image.strides[0], QImage.Format_Grayscale8).copy()

    def ui(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(20, 16, 20, 16)
        root.addWidget(label("实验室自主巡检", "title"))
        toolbar = QHBoxLayout()
        self.mapping_button = button("开始建图", self.toggle_mapping)
        toolbar.addWidget(self.mapping_button)
        toolbar.addWidget(button("保存 SLAM 地图", self.save_map))
        toolbar.addWidget(button("打开地图", self.open_map))
        toolbar.addWidget(button("打开任务", self.open_task))
        toolbar.addWidget(button("相机画面", self.show_camera))
        toolbar.addStretch()
        self.map_name = label(self.grid.path.name)
        toolbar.addWidget(self.map_name)
        root.addLayout(toolbar)
        position = QHBoxLayout()
        self.pose_label = label("等待地图定位", "hint")
        position.addWidget(self.pose_label, 1)
        self.localization_button = button("启动定位", self.toggle_localization)
        position.addWidget(self.localization_button)
        root.addLayout(position)
        content = QHBoxLayout()
        self.canvas = MapCanvas(self)
        content.addWidget(self.canvas, 7)
        panel = QFrame(objectName="panel")
        sidebar = QVBoxLayout(panel)
        sidebar.addWidget(label("地图标定"))
        self.tool = QComboBox()
        for text, role in (("离桩固定起点", "start"), ("普通巡航点", "waypoint"), ("D1 门线", "D1-line"),
                           ("D1 主观察点", "D1-main"), ("D1 备用观察点", "D1-alt"), ("D2 门线", "D2-line"),
                           ("D2 主观察点", "D2-main"), ("D2 备用观察点", "D2-alt"), ("自定义终点", "finish")):
            self.tool.addItem(text, role)
        self.tool.currentIndexChanged.connect(self.change_tool)
        sidebar.addWidget(self.tool)
        self.hint = label("先点位置，再点机器人要面对的方向", "hint")
        self.hint.setWordWrap(True)
        sidebar.addWidget(self.hint)
        self.capture_pose_button = button("用 TB4 当前位置标点", self.capture_pose)
        self.capture_pose_button.setEnabled(False)
        sidebar.addWidget(self.capture_pose_button)
        sidebar.addWidget(label("路线顺序"))
        self.route = QListWidget()
        sidebar.addWidget(self.route, 2)
        edits = QHBoxLayout()
        edits.addWidget(button("上移", lambda: self.reorder(-1)))
        edits.addWidget(button("下移", lambda: self.reorder(1)))
        edits.addWidget(button("撤销标点", self.undo))
        sidebar.addLayout(edits)
        sidebar.addWidget(button("保存任务", self.save_task))
        self.run_button = button("保存并启动真机巡检", self.start_task)
        self.run_button.setObjectName("run")
        sidebar.addWidget(self.run_button)
        sidebar.addWidget(label("建图与巡检进度"))
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.document().setMaximumBlockCount(300)
        sidebar.addWidget(self.log, 2)
        content.addWidget(panel, 4)
        root.addLayout(content, 1)

    def telemetry_process(self, handler):
        process = QProcess(self)
        self.telemetry_buffers[process] = bytearray()
        process.readyReadStandardOutput.connect(lambda: self.read_telemetry(process, handler))
        process.readyReadStandardError.connect(process.readAllStandardError)
        return process

    def read_telemetry(self, process, handler):
        buffer = self.telemetry_buffers[process]
        buffer.extend(bytes(process.readAllStandardOutput()))
        if len(buffer) > 512000:
            buffer.clear()
            return
        while (end := buffer.find(b"\n")) >= 0:
            line = bytes(buffer[:end])
            del buffer[:end + 1]
            try:
                handler(json.loads(line))
            except (KeyError, TypeError, ValueError):
                continue

    def start_local_feed(self):
        self.start_local_ros(self.local_pose, ["python3", "-u", str(ROOT / "live_view.py"), "initialpose"])

    def start_local_ros(self, process, args):
        process.start("bash", ["-c", 'source "$1" && shift && exec "$@"', "tb4", str(ROS_ENV), *args])

    def start_remote_feed(self, process, mode):
        self.telemetry_buffers[process].clear()
        process.start("ssh", [*SSH, f"source /etc/turtlebot4/setup.bash && exec timeout 20m python3 -u - {mode}"])

    def send_remote_script(self, process):
        process.write((ROOT / "live_view.py").read_bytes())
        process.closeWriteChannel()

    def on_pose(self, data):
        if "status" in data:
            self.hint.setText(data["status"])
        elif all(math.isfinite(v) for v in data["pose"]):
            self.live_pose = (time.monotonic(), data)

    def current_pose(self):
        if self.live_pose is None:
            return None
        received, data = self.live_pose
        if time.monotonic() - received > POSE_MAX_AGE or not data["localized"]:
            return None
        actual, expected = data["map"], self.map_key
        if (len(actual) == len(expected) and actual[-1] == expected[-1]
                and all(math.isclose(a, b, abs_tol=1e-5) for a, b in zip(actual[:-1], expected[:-1]))
                and self.grid.contains(data["pose"])):
            return data["pose"]
        return None

    def refresh_live(self):
        pose = self.current_pose()
        if pose:
            x, y, yaw = pose
            message = f"TB4  位置 ({x:.2f}, {y:.2f}) 米   朝向 {math.degrees(yaw):.0f}°"
        elif self.live_pose and time.monotonic() - self.live_pose[0] < POSE_MAX_AGE:
            message = "等待定位收敛，并核对实时地图与当前地图"
        else:
            message = "等待地图定位，可启动定位或连接正在运行的巡检"
        self.pose_label.setText(message)
        self.capture_pose_button.setEnabled(bool(pose) and not self.tool.currentData().endswith("-line"))
        self.canvas.update()
        if hasattr(self, "camera_dialog") and self.camera_dialog.isVisible():
            self.render_camera()

    def capture_pose(self):
        pose = self.current_pose()
        role = self.tool.currentData()
        if pose and not role.endswith("-line"):
            self.change_tool()
            self.store_mark(role, pose[:2], None, list(pose))

    def toggle_localization(self):
        if self.localization.state() != QProcess.NotRunning:
            self.stop_localization()
            return
        if self.mapping.state() != QProcess.NotRunning or self.job.state() != QProcess.NotRunning:
            self.hint.setText("正在建图或巡检，请使用当前运行的定位")
            return
        self.seed_mode = True
        self.anchor = None
        self.localization_button.setText("停止定位")
        self.hint.setText("先点机器人实际位置，再点车头方向，给定位提供初始估计")
        self.localization_map = TemporaryDirectory(prefix="tb4-localization-", dir="/tmp")
        directory = Path(self.localization_map.name)
        # Humble's launch YAML can escape Unicode paths before map_server opens them.
        metadata = yaml.safe_load(self.grid.path.read_bytes())
        metadata["image"] = "map" + self.grid.image_path.suffix
        shutil.copyfile(self.grid.image_path, directory / metadata["image"])
        map_file = directory / "map.yaml"
        map_file.write_text(yaml.safe_dump(metadata))
        self.start_local_ros(self.localization, ["bash", str(ROOT / "localize_view.sh"), str(map_file)])

    def stop_localization(self):
        if self.localization.processId():
            os.kill(self.localization.processId(), signal.SIGINT)
        self.localization_button.setEnabled(False)

    def localization_finished(self, exit_code=0, *_args):
        if self.localization_map is not None:
            self.localization_map.cleanup()
            self.localization_map = None
        self.localization_button.setText("启动定位")
        self.localization_button.setEnabled(True)
        self.seed_mode = False
        self.anchor = None
        self.live_pose = None
        if exit_code and not self.start_after_localization:
            self.hint.setText("定位未启动或已退出，详情见下方日志")
        if self.start_after_localization:
            self.start_after_localization = False
            self.start_task()

    def localization_error(self, error):
        if error == QProcess.FailedToStart:
            self.localization_finished()
            self.hint.setText(self.localization.errorString())

    def show_camera(self):
        if not hasattr(self, "camera_dialog"):
            self.camera_dialog = QDialog(self)
            self.camera_dialog.setWindowTitle("TB4 实时相机")
            self.camera_dialog.resize(520, 430)
            layout = QVBoxLayout(self.camera_dialog)
            self.camera_label = label("正在连接相机…")
            self.camera_label.setAlignment(Qt.AlignCenter)
            self.camera_label.setMinimumSize(250, 250)
            self.camera_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
            layout.addWidget(self.camera_label)
            self.camera_dialog.finished.connect(self.close_camera)
            self.camera_process.started.connect(lambda: self.send_remote_script(self.camera_process))
        self.camera_dialog.show()
        self.camera_dialog.raise_()
        if self.camera_process.state() == QProcess.NotRunning:
            self.start_remote_feed(self.camera_process, "camera")

    def on_camera(self, data):
        image = QImage.fromData(base64.b64decode(data["image"], validate=True), "JPEG")
        if not image.isNull():
            self.camera_frame = image
            self.camera_seen = time.monotonic()

    def render_camera(self):
        if self.camera_frame is None or time.monotonic() - self.camera_seen > 2:
            self.camera_label.clear()
            self.camera_label.setText("等待相机画面，可关闭窗口后重连")
            return
        self.camera_label.setPixmap(QPixmap.fromImage(self.camera_frame).scaled(
            self.camera_label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def close_camera(self, *_args):
        self.camera_process.kill()
        self.camera_frame = None

    def change_tool(self):
        self.seed_mode = False
        self.anchor = None
        self.hint.setText("依次点击两侧门框内缘" if self.tool.currentData().endswith("-line") else
                          "先点位置，再点机器人要面对的方向")
        self.canvas.update()

    def mark(self, point):
        role = "initial" if self.seed_mode else self.tool.currentData()
        if self.anchor is None:
            self.anchor = point
            self.hint.setText("点击另一侧门框" if role.endswith("-line") else "点击朝向，形成箭头")
            self.canvas.update()
            return
        first, self.anchor = self.anchor, None
        if math.dist(first, point) < 0.10:
            self.hint.setText("两次点击距离过短，请重标")
            return
        pose = [*first, math.atan2(point[1] - first[1], point[0] - first[0])]
        if role == "initial":
            self.live_pose = None
            self.local_pose.write((json.dumps(pose) + "\n").encode())
            self.hint.setText("已提交初始位姿，等待定位收敛。可再次点击位置与朝向修正")
            self.canvas.update()
            return
        self.change_tool()
        self.store_mark(role, first, point, pose)

    def store_mark(self, role, first, point, pose):
        if not role.endswith("-line"):
            try:
                self.grid.validate_pose(pose, self.tool.currentText())
            except ValueError as error:
                self.hint.setText(str(error))
                return
        self.undo_stack.append(deepcopy(self.spec))
        if role in {"start", "finish"}:
            self.spec[role] = pose
        elif role == "waypoint":
            number = 1 + sum("door" not in row for row in self.spec["route"])
            self.spec["route"].append({"id": f"P{number}", "pose": pose})
        else:
            name, kind = role.split("-")
            door = self.spec["doors"].setdefault(name, {})
            if kind == "line":
                door.update(a=list(first), b=list(point))
            elif kind == "alt":
                door["alternate"] = pose
            else:
                entry = {"id": name, "door": name, "pose": pose}
                existing = next((index for index, row in enumerate(self.spec["route"]) if row.get("door") == name), None)
                if existing is None:
                    self.spec["route"].append(entry)
                else:
                    self.spec["route"][existing] = entry
        self.refresh()

    def undo(self):
        if self.undo_stack:
            self.spec = self.undo_stack.pop()
            self.refresh()

    def reorder(self, step):
        current = self.route.currentRow()
        route = self.spec["route"]
        target = current + step
        if current < 0 or not 0 <= target < len(route):
            return
        self.undo_stack.append(deepcopy(self.spec))
        route[current], route[target] = route[target], route[current]
        self.refresh()
        self.route.setCurrentRow(target)

    def refresh(self):
        self.map_name.setText(self.grid.path.name)
        self.route.clear()
        for index, row in enumerate(self.spec["route"], start=1):
            self.route.addItem(f"{index}  {row['id']}  {'观察门' if row.get('door') else '巡检'}")
        self.canvas.update()

    def use_map(self, path):
        self.grid = GridMap.load(path)
        self.raster = self.image()
        self.map_key = map_signature(self.grid)
        self.live_pose = None
        self.spec, self.undo_stack, self.saved = {"doors": {}, "route": []}, [], None
        self.door_status.clear()
        self.change_tool()
        self.refresh()

    def open_map(self):
        if self.localization.state() != QProcess.NotRunning:
            self.stop_localization()
        path, _ = QFileDialog.getOpenFileName(self, "打开 ROS 地图", str(self.grid.path.parent), "ROS 地图 (*.yaml)")
        if path:
            try:
                self.use_map(path)
            except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as error:
                self.hint.setText(str(error))

    def open_task(self):
        if self.localization.state() != QProcess.NotRunning:
            self.stop_localization()
        path, _ = QFileDialog.getOpenFileName(self, "打开巡检任务", str(DEFAULT_MISSION.parent), "巡检任务 (*.yaml)")
        if path:
            try:
                mission = Mission.load(path)
                self.use_map(mission.grid.path)
                self.spec = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
                self.saved = Path(path)
                self.refresh()
            except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as error:
                self.hint.setText(str(error))

    def persist(self, path):
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            save_plan(path, self.grid, self.spec)
        except (OSError, ValueError, KeyError, TypeError) as error:
            self.hint.setText(str(error))
            return False
        self.saved = path
        self.hint.setText(f"已保存 {path.name}")
        return True

    def save_task(self):
        path, _ = QFileDialog.getSaveFileName(self, "保存巡检任务", str(self.saved or DEFAULT_MISSION), "巡检任务 (*.yaml)")
        if path:
            self.persist(Path(path))

    def start_task(self):
        if self.mapping.state() != QProcess.NotRunning:
            self.hint.setText("建图正在停止，请等它退出" if self.mapping_stopping else
                              "建图仍在运行。保存地图后，点击上方「停止建图」")
            return
        if self.job.state() != QProcess.NotRunning:
            self.hint.setText("地图正在保存，请稍候" if self.pending_map else "已有巡检任务在运行")
            return
        if self.localization.state() != QProcess.NotRunning:
            self.start_after_localization = True
            self.stop_localization()
            return
        if self.persist(self.saved or DEFAULT_MISSION):
            self.door_status.clear()
            self.canvas.update()
            self.run_button.setEnabled(False)
            self.live_pose = None
            self.local_pose.kill()
            self.start_remote_feed(self.remote_pose, "pose")
            self.job.start(sys.executable, [str(ROOT / "execute_task.py"), str(self.saved)])

    def toggle_mapping(self):
        if self.localization.state() != QProcess.NotRunning:
            self.stop_localization()
            self.hint.setText("定位正在退出，退出后可开始建图")
            return
        if self.pending_map:
            self.hint.setText("地图正在保存，保存完成后再停止建图")
            return
        if self.mapping.state() != QProcess.NotRunning:
            self.stop_mapping()
            return
        if self.job.state() != QProcess.NotRunning:
            self.hint.setText("地图正在保存，请稍候" if self.pending_map else "巡检结束后可以开始建图")
            return
        self.mapping_button.setEnabled(False)
        self.mapping_button.setText("正在启动建图…")
        self.mapping.start("bash", [str(ROOT / "mapping.sh"), "start"])

    def mapping_started(self):
        self.mapping_button.setText("停止建图")
        self.mapping_button.setEnabled(True)
        self.hint.setText("建图已启动。完成覆盖后先保存地图，再停止建图")

    def mapping_finished(self, exit_code, _status):
        expected = self.mapping_stopping
        self.mapping_stopping = False
        self.mapping_timer.stop()
        self.mapping_button.setText("开始建图")
        self.mapping_button.setEnabled(True)
        self.hint.setText("建图已停止，可以启动已标定的巡检任务" if expected or exit_code == 0 else
                          "建图启动或运行失败，请看下方日志")

    def mapping_error(self, error):
        if error == QProcess.FailedToStart:
            self.mapping_finished(1, None)
            self.log.appendPlainText(self.mapping.errorString())

    def signal_mapping(self, sig, send_to_group=False):
        pid = self.mapping.processId()
        if not pid:
            return
        try:
            if send_to_group and os.getpgid(pid) == pid:
                os.killpg(pid, sig)
            else:
                os.kill(pid, sig)
        except ProcessLookupError:
            pass

    def stop_mapping(self):
        if self.mapping_stopping:
            return
        self.mapping_stopping = True
        self.mapping_button.setText("正在停止建图…")
        self.mapping_button.setEnabled(False)
        self.hint.setText("正在等待建图节点退出")
        self.signal_mapping(signal.SIGINT)
        self.mapping_timer.start(11000)

    def terminate_mapping(self):
        pid = self.mapping.processId()
        if not pid or not self.mapping_stopping:
            return
        self.signal_mapping(signal.SIGTERM, send_to_group=True)
        QTimer.singleShot(3000, lambda: self.kill_mapping(pid))

    def kill_mapping(self, pid):
        if self.mapping_stopping and self.mapping.processId() == pid:
            self.signal_mapping(signal.SIGKILL, send_to_group=True)

    def save_map(self):
        if self.job.state() != QProcess.NotRunning:
            return
        path, _ = QFileDialog.getSaveFileName(self, "保存 SLAM 地图", str(self.grid.path.parent / "lab_new.yaml"), "ROS 地图 (*.yaml)")
        if path:
            self.pending_map = Path(path).with_suffix(".yaml")
            self.job.start("bash", [str(ROOT / "mapping.sh"), "save", str(self.pending_map)])

    def read_process(self, process, stderr=False):
        value = process.readAllStandardError() if stderr else process.readAllStandardOutput()
        if process == self.job and not stderr:
            self.job_buffer += bytes(value)
            lines = self.job_buffer.split(b"\n")
            self.job_buffer = lines.pop()
            for line in lines:
                if line.startswith(b"TB4_EVENT "):
                    try:
                        event = json.loads(line.removeprefix(b"TB4_EVENT "))
                        if event.get("event") == "door_result":
                            self.door_status[event["door"]] = event["state"]
                            self.canvas.update()
                    except (TypeError, KeyError, ValueError):
                        pass
                elif line.strip():
                    self.log.appendPlainText(line.decode(errors="replace"))
            return
        text = bytes(value).decode(errors="replace").strip()
        if text:
            self.log.appendPlainText(text)

    def job_done(self, exit_code, _status):
        self.run_button.setEnabled(True)
        if self.pending_map:
            path, self.pending_map = self.pending_map, None
            if exit_code == 0:
                self.use_map(path)
                self.hint.setText("地图已加载。检查地图后标点，启动巡检前停止建图")
        else:
            self.live_pose = None
            self.remote_pose.kill()
            if self.local_pose.state() == QProcess.NotRunning:
                self.start_local_feed()
            self.hint.setText("本轮巡检已结束" if exit_code == 0 else "任务未完成，请看下方记录")

    def job_error(self, error):
        if error == QProcess.FailedToStart:
            self.log.appendPlainText(self.job.errorString())
            self.job_done(1, None)

    def closeEvent(self, event):
        self.start_after_localization = False
        self.health_timer.stop()
        if self.localization.state() != QProcess.NotRunning:
            self.stop_localization()
            if not self.localization.waitForFinished(5000):
                self.localization.kill()
                self.localization.waitForFinished(500)
        for process in (self.local_pose, self.remote_pose, self.camera_process):
            if process.state() != QProcess.NotRunning:
                process.kill()
                process.waitForFinished(500)
        if self.mapping.state() != QProcess.NotRunning:
            self.stop_mapping()
            if not self.mapping.waitForFinished(11000):
                self.signal_mapping(signal.SIGTERM, send_to_group=True)
                if not self.mapping.waitForFinished(3000):
                    self.kill_mapping(self.mapping.processId())
                    self.mapping.waitForFinished(1500)
        if self.job.state() != QProcess.NotRunning:
            self.job.terminate()
            self.job.waitForFinished(1000)
        super().closeEvent(event)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, default=DEFAULT_MAP)
    parser.add_argument("--task", type=Path)
    args = parser.parse_args()
    app = QApplication([sys.argv[0]])
    app.setFont(QFont("Noto Sans CJK SC", 10))
    mission = Mission.load(args.task) if args.task else None
    window = Editor(mission.grid.path if mission else args.map)
    if mission:
        window.spec = yaml.safe_load(args.task.read_text(encoding="utf-8"))
        window.saved = args.task.resolve()
        window.refresh()
        window.setWindowTitle(f"TB4 实验室巡检 · {args.task.name}")
    window.show()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
