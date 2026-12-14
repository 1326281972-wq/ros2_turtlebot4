#!/usr/bin/env python3
"""Desktop window for TB4 camera observations and local visual reasoning."""

import os
import argparse
from datetime import datetime
from pathlib import Path
import secrets
import signal
import socket
import struct
import sys
from threading import Thread
import time
import urllib.request

from PyQt5.QtCore import QByteArray, QBuffer, QIODevice, QProcess, QTimer, Qt, pyqtSignal
from PyQt5.QtGui import QFont, QImage, QImageReader, QPixmap
from PyQt5.QtWidgets import (QApplication, QComboBox, QFileDialog, QFrame, QHBoxLayout, QLabel, QPushButton,
                             QPlainTextEdit, QSizePolicy, QVBoxLayout, QWidget)

from vision_model import ENDPOINT_MODEL, assess


ROOT = Path(__file__).resolve().parent
MODEL = ROOT / "models/Qwen3VL-2B-Instruct-Q4_K_M.gguf"
PROJECTOR = ROOT / "models/mmproj-Qwen3VL-2B-Instruct-Q8_0.gguf"
SERVER = ROOT / "runtime/llama-server"

STYLE = """
QWidget#root { background:#101722; color:#e7eef8; }
QFrame#card { background:#172232; border:1px solid #2a3a50; border-radius:14px; }
QLabel { color:#e7eef8; }
QLabel#heading { font-size:27px; font-weight:700; }
QLabel#subtle { color:#aab9cd; font-size:13px; }
QLabel#section { color:#dce7f6; font-size:15px; font-weight:700; }
QLabel#status { font-size:33px; font-weight:700; color:#f0f5ff; }
QLabel#viewer { background:#0a111b; border-radius:9px; color:#99aac1; font-size:16px; }
QPushButton, QComboBox { background:#23334a; color:#eef4ff; border:1px solid #3b5171;
                        border-radius:7px; padding:8px 13px; min-height:21px; }
QPushButton:hover, QComboBox:hover { background:#304563; }
QPushButton#run { background:#87e6cf; color:#122c31; border:0; font-weight:700; }
QPushButton#run:hover { background:#a4f4e2; }
QPushButton:disabled, QPushButton#run:disabled { background:#283547; color:#8c9aaf; }
QComboBox QAbstractItemView { background:#23334a; color:#eef4ff; selection-background-color:#425f87; }
QPlainTextEdit { background:#172232; color:#d9e5f3; border:0; font-size:14px; }
"""


def label(text, role):
    item = QLabel(text)
    item.setObjectName(role)
    item.setTextFormat(Qt.PlainText)
    return item


class Preview(QLabel):
    def __init__(self):
        super().__init__("连接 TB4 或打开一张图片")
        self.setObjectName("viewer")
        self.setAlignment(Qt.AlignCenter)
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.setMinimumSize(400, 300)
        self.image = None

    def show_image(self, image):
        self.image = image
        self.refresh()

    def refresh(self):
        if self.image is not None:
            self.setPixmap(self.image.scaled(self.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.refresh()

    def reset(self, message):
        self.image = None
        self.clear()
        self.setText(message)


class VisionWindow(QWidget):
    completed = pyqtSignal(int, object, str)

    def __init__(self, host):
        super().__init__()
        self.host = host
        self.setWindowTitle("TB4 本地视觉决策")
        self.setObjectName("root")
        self.resize(1130, 680)
        self.setMinimumSize(840, 550)
        self.setStyleSheet(STYLE)
        self.camera = QProcess(self)
        self.server = QProcess(self)
        self.buffer = bytearray()
        self.camera_error = ""
        self.server_error = ""
        self.frame = None
        self.frame_received = 0.0
        self.camera_opened_at = 0.0
        self.source = None
        self.source_generation = 0
        self.ready = False
        self.running = False
        self.build_interface()
        self.completed.connect(self.show_result)
        self.camera.readyReadStandardOutput.connect(self.read_camera)
        self.camera.readyReadStandardError.connect(self.read_camera_error)
        self.camera.finished.connect(self.camera_stopped)
        self.camera.errorOccurred.connect(self.camera_failed)
        self.server.readyReadStandardError.connect(self.read_server_error)
        self.server.readyReadStandardOutput.connect(lambda: self.server.readAllStandardOutput())
        self.server.errorOccurred.connect(self.server_failed)
        self.server.finished.connect(self.server_stopped)
        self.health_timer = QTimer(self)
        self.health_timer.timeout.connect(self.refresh_health)
        self.health_timer.start(1000)
        self.start_model()

    def build_interface(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(24, 20, 24, 24)
        layout.setSpacing(15)
        title = QHBoxLayout()
        title.addWidget(label("TB4 本地视觉决策", "heading"))
        title.addStretch()
        self.model_status = label("正在加载 Qwen3-VL", "subtle")
        title.addWidget(self.model_status)
        layout.addLayout(title)

        row = QHBoxLayout()
        row.setSpacing(14)
        layout.addLayout(row, 1)

        left = QFrame(objectName="card")
        left_layout = QVBoxLayout(left)
        left_layout.setContentsMargins(14, 14, 14, 14)
        left_layout.setSpacing(10)
        toolbar = QHBoxLayout()
        self.source_status = label("画面来源", "section")
        toolbar.addWidget(self.source_status)
        toolbar.addStretch()
        self.file_button = QPushButton("打开图片")
        self.file_button.clicked.connect(self.open_image)
        self.camera_button = QPushButton("连接 TB4")
        self.camera_button.clicked.connect(self.toggle_camera)
        toolbar.addWidget(self.file_button)
        toolbar.addWidget(self.camera_button)
        left_layout.addLayout(toolbar)
        self.preview = Preview()
        left_layout.addWidget(self.preview, 1)
        row.addWidget(left, 7)

        right = QFrame(objectName="card")
        right_layout = QVBoxLayout(right)
        right_layout.setContentsMargins(18, 17, 18, 17)
        right_layout.setSpacing(12)
        right_layout.addWidget(label("识别任务", "section"))
        self.mode = QComboBox()
        self.mode.addItem("门状态", "door")
        self.mode.addItem("通用物品", "scene")
        self.mode.currentIndexChanged.connect(self.reset_result)
        right_layout.addWidget(self.mode)
        self.run_button = QPushButton("识别这帧")
        self.run_button.setObjectName("run")
        self.run_button.clicked.connect(self.analyze)
        self.run_button.setEnabled(False)
        right_layout.addWidget(self.run_button)
        self.status = label("等待画面", "status")
        self.status.setWordWrap(True)
        right_layout.addWidget(self.status)
        self.result_time = label("", "subtle")
        right_layout.addWidget(self.result_time)
        self.details = QPlainTextEdit()
        self.details.setReadOnly(True)
        self.details.setPlaceholderText("识别后在这里查看画面依据。")
        right_layout.addWidget(self.details, 1)
        row.addWidget(right, 3)

    def start_model(self):
        if any(not path.is_file() for path in (MODEL, PROJECTOR, SERVER)):
            self.model_status.setText("模型文件不完整")
            self.details.setPlainText("当前目录需要官方 Qwen3-VL 权重、视觉投影文件和 llama-server。")
            return
        with socket.socket() as listener:
            listener.bind(("127.0.0.1", 0))
            port = listener.getsockname()[1]
        self.endpoint = f"http://127.0.0.1:{port}"
        self.api_key = secrets.token_urlsafe(24)
        self.server.setWorkingDirectory(str(ROOT))
        self.server.start(str(SERVER), ["--host", "127.0.0.1", "--port", str(port), "--model", str(MODEL),
                                        "--mmproj", str(PROJECTOR), "--alias", ENDPOINT_MODEL, "--ctx-size", "4096",
                                        "--threads", "8", "--parallel", "1", "--n-gpu-layers", "0",
                                        "--api-key", self.api_key])

    def read_server_error(self):
        self.server_error = (self.server_error + bytes(self.server.readAllStandardError()).decode(errors="replace"))[-5000:]

    def server_failed(self, _error):
        self.model_status.setText("本地模型启动失败")
        self.details.setPlainText(self.server.errorString())

    def server_stopped(self, _exit_code, _exit_status):
        self.ready = False
        self.model_status.setText("本地模型已退出")
        if self.server_error:
            self.details.setPlainText(self.server_error[-1400:])
        self.update_button()

    def refresh_health(self):
        if self.server.state() == QProcess.Running and not self.ready:
            try:
                request = urllib.request.Request(self.endpoint + "/health",
                                                 headers={"Authorization": "Bearer " + self.api_key})
                with urllib.request.urlopen(request, timeout=0.20) as response:
                    self.ready = response.status == 200
            except OSError:
                pass
            if self.ready:
                self.model_status.setText("Qwen3-VL 2B · 本机运行")
        if self.source == "camera" and self.frame is not None and time.monotonic() - self.frame_received > 3:
            self.frame = None
            self.preview.reset("等待相机恢复画面")
            self.source_status.setText("TB4 相机 · 画面中断")
            if not self.result_time.text():
                self.status.setText("相机画面已中断")
        elif self.source == "camera" and self.frame is None and time.monotonic() - self.camera_opened_at > 15:
            self.preview.reset("连接已建立，等待 OAK-D 彩色画面")
        self.update_button()

    def update_button(self):
        self.run_button.setEnabled(self.ready and self.frame is not None and not self.running)

    def reset_result(self):
        self.source_generation += 1
        self.status.setText("可以识别" if self.frame is not None else "等待画面")
        self.status.setStyleSheet("")
        self.details.clear()
        self.result_time.clear()
        self.update_button()

    def toggle_camera(self):
        if self.camera.state() != QProcess.NotRunning:
            self.camera.closeWriteChannel()
            self.camera_button.setEnabled(False)
            return
        self.source = "camera"
        self.camera_opened_at = time.monotonic()
        self.frame = None
        self.reset_result()
        self.buffer.clear()
        self.camera_error = ""
        self.preview.reset("正在连接 TB4 的 OAK-D 相机…")
        self.source_status.setText("TB4 相机")
        self.camera_button.setText("断开 TB4")
        self.camera.start("ssh", ["-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes", "-o",
                                  "UpdateHostKeys=no", "-o", "ConnectTimeout=6", "-o", "ServerAliveInterval=5",
                                  "-o", "ServerAliveCountMax=2", self.host,
                                  "bash ~/tb4_vlm_camera/start_camera.sh"])

    def camera_failed(self, _error):
        self.camera_error += "\n" + self.camera.errorString()
        if self.camera.state() == QProcess.NotRunning:
            self.camera_stopped(1, None)

    def read_camera_error(self):
        self.camera_error = (self.camera_error + bytes(self.camera.readAllStandardError()).decode(errors="replace"))[-4000:]

    def camera_stopped(self, exit_code, _exit_status):
        self.camera_button.setText("连接 TB4")
        self.camera_button.setEnabled(True)
        if self.source == "camera":
            self.source = None
            self.frame = None
            self.preview.reset("TB4 相机已断开")
            self.source_status.setText("画面来源")
            self.reset_result()
            if exit_code:
                self.status.setText("相机连接失败")
                self.details.setPlainText(self.camera_error.strip()[-1000:] or f"SSH 退出码 {exit_code}")

    def read_camera(self):
        self.buffer.extend(bytes(self.camera.readAllStandardOutput()))
        newest = None
        while len(self.buffer) >= 4:
            size = struct.unpack_from("!I", self.buffer)[0]
            if not 0 < size <= 2_000_000:
                self.camera_error += "\n相机返回了无效的图像数据。"
                self.camera.kill()
                return
            if len(self.buffer) < size + 4:
                break
            newest = bytes(self.buffer[4:size + 4])
            del self.buffer[:size + 4]
        if newest and self.source == "camera":
            self.show_frame(newest)

    def show_frame(self, data):
        image = QPixmap()
        if not image.loadFromData(data, "JPEG"):
            return
        reconnecting = self.frame is None
        self.frame = data
        self.frame_received = time.monotonic()
        self.preview.show_image(image)
        if self.source == "camera":
            self.source_status.setText("TB4 相机")
        if reconnecting and not self.result_time.text():
            self.status.setText("可以识别")
        self.update_button()

    def open_image(self):
        filename, _ = QFileDialog.getOpenFileName(self, "打开图片", "", "图片 (*.jpg *.jpeg *.png *.webp *.bmp)")
        if filename:
            self.load_image(filename)

    def load_image(self, filename):
        reader = QImageReader(filename)
        reader.setAutoTransform(True)
        size = reader.size()
        if size.isValid():
            size.scale(768, 768, Qt.KeepAspectRatio)
            reader.setScaledSize(size)
        image = reader.read()
        if image.isNull():
            self.details.setPlainText(f"无法读取图片：{reader.errorString()}")
            return
        data = QByteArray()
        buffer = QBuffer(data)
        buffer.open(QIODevice.WriteOnly)
        image.convertToFormat(QImage.Format_RGB888).save(buffer, "JPEG", 90)
        if self.camera.state() != QProcess.NotRunning:
            self.camera.closeWriteChannel()
        self.source = "file"
        self.frame = None
        self.source_status.setText("本地图片")
        self.reset_result()
        self.show_frame(bytes(data))

    def analyze(self):
        if not self.ready or self.frame is None or self.running:
            return
        self.running = True
        self.mode.setEnabled(False)
        self.status.setText("正在识别…")
        self.status.setStyleSheet("")
        self.details.clear()
        self.result_time.setText(datetime.now().strftime("取帧 %H:%M:%S"))
        self.update_button()
        Thread(target=self.ask_model, args=(self.source_generation, self.frame, self.mode.currentData()), daemon=True).start()

    def ask_model(self, generation, frame, mode):
        try:
            result = assess(self.endpoint, frame, mode, self.api_key)
        except (OSError, ValueError, KeyError, IndexError, TypeError) as error:
            self.completed.emit(generation, None, str(error))
        else:
            self.completed.emit(generation, result, "")

    def show_result(self, generation, result, error):
        self.running = False
        self.mode.setEnabled(True)
        self.update_button()
        if generation != self.source_generation:
            return
        if error:
            self.status.setText("无法确认")
            self.details.setPlainText(f"本次模型推理失败：{error}")
            return
        self.status.setText(result.title)
        color = {"open": "#9ce9d0", "closed": "#c2d4f5", "ajar": "#f6d388", "unknown": "#f6d388"}.get(result.state)
        if color:
            self.status.setStyleSheet(f"color:{color}")
        self.details.setPlainText(result.evidence)

    def closeEvent(self, event):
        if self.camera.state() != QProcess.NotRunning:
            self.camera.closeWriteChannel()
            if not self.camera.waitForFinished(5200):
                self.camera.terminate()
                self.camera.waitForFinished(700)
        if self.server.state() != QProcess.NotRunning:
            self.server.terminate()
            if not self.server.waitForFinished(1800):
                self.server.kill()
                self.server.waitForFinished(700)
        event.accept()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default=os.environ.get("TB4_HOST", "ubuntu@tb4.local"))
    parser.add_argument("--image", type=Path)
    parser.add_argument("--camera", action="store_true", help="Connect to TB4 when the window opens")
    args = parser.parse_args()
    if args.host.startswith("-"):
        parser.error("--host must be an SSH host or user@address")
    app = QApplication([sys.argv[0]])
    app.setFont(QFont("Noto Sans CJK SC", 10))
    window = VisionWindow(args.host)
    signal.signal(signal.SIGTERM, lambda *_: window.close())
    window.show()
    if args.image:
        window.load_image(str(args.image))
    elif args.camera:
        window.toggle_camera()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
