#!/usr/bin/env python3
import os
import sys
import time
import signal
import subprocess
import threading
import re
import json
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import String
from sensor_msgs.msg import JointState, Image
from nav_msgs.msg import Odometry
from control_msgs.action import GripperCommand
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint

try:
    from ros_gz_interfaces.srv import ControlWorld
except Exception:
    ControlWorld = None

from PyQt5.QtCore import Qt, QTimer, QObject, pyqtSignal
from PyQt5.QtGui import QImage, QPixmap, QFont
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QPushButton, QVBoxLayout,
    QHBoxLayout, QGridLayout, QTabWidget, QFrame, QMessageBox, QComboBox,
    QDialog, QSizePolicy, QGroupBox, QScrollArea
)
import pyqtgraph as pg


JOINT_NAMES = [
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"
]
JOINT_LABELS = ["J1", "J2", "J3", "J4", "J5", "J6"]


class WorldControlSignals(QObject):
    """Deliver Gazebo control results safely from worker threads to Qt."""
    completed = pyqtSignal(bool, str, bool)


class DashboardRosNode(Node):
    def __init__(self):
        super().__init__("ur5e_dashboard")
        self.data_lock = threading.Lock()
        self.joint_positions = {}
        self.joint_velocities = {}
        self.home_positions = None
        self.position_history = [deque(maxlen=360) for _ in range(6)]
        self.velocity_history = [deque(maxlen=360) for _ in range(6)]
        self.time_history = deque(maxlen=360)
        self.start_time = time.monotonic()
        self.latest_image = None
        self.conveyor_state = "CONNECTING"
        self.current_product = "-"
        self.last_lifted = "-"
        self.last_completed = "-"
        self.last_failed = "-"
        self.completed_count = 0
        self.classification_counts = {"RED": 0, "GREEN": 0, "BLUE": 0, "TOTAL": 0}
        self.zone1_speed = 0.0
        self.zone2_speed = 0.0
        self.last_robot_action = "Chưa có lệnh"
        self.manual_goal_active = False

        self.command_pub = self.create_publisher(
            String, "/conveyor/system_command", 10)

        self.create_subscription(
            String, "/conveyor/state", self._state_cb, 10)
        self.create_subscription(
            String, "/conveyor/classification_counts", self._classification_counts_cb, 10)
        self.create_subscription(
            String, "/conveyor/product_ready", self._ready_cb, 10)
        self.create_subscription(
            String, "/robot/pick_lifted", self._lifted_cb, 10)
        self.create_subscription(
            String, "/robot/pick_place_done", self._done_cb, 10)
        self.create_subscription(
            String, "/robot/pick_place_failed", self._failed_cb, 10)
        self.create_subscription(
            JointState, "/joint_states", self._joint_cb, 20)
        self.create_subscription(
            Image, "/camera/image_raw", self._image_cb, 5)
        self.create_subscription(
            Odometry, "/conveyor/zone1/odometry", self._zone1_cb, 10)
        self.create_subscription(
            Odometry, "/conveyor/zone2/odometry", self._zone2_cb, 10)

        self.move_group_client = ActionClient(
            self, MoveGroup, "/move_action")
        self.gripper_client = ActionClient(
            self, GripperCommand, "/gripper_controller/gripper_cmd")

        self.world_client = None
        if ControlWorld is not None:
            self.world_client = self.create_client(
                ControlWorld, "/world/two_conveyor_test/control")

    def _state_cb(self, msg):
        with self.data_lock:
            self.conveyor_state = msg.data

    def _classification_counts_cb(self, msg):
        try:
            values = json.loads(msg.data)
            counts = {
                "RED": max(0, int(values.get("RED", 0))),
                "GREEN": max(0, int(values.get("GREEN", 0))),
                "BLUE": max(0, int(values.get("BLUE", 0))),
                "TOTAL": max(0, int(values.get("TOTAL", 0))),
            }
            with self.data_lock:
                self.classification_counts = counts
                self.completed_count = counts["TOTAL"]
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            self.get_logger().warning(f"Invalid classification counts: {exc}")

    def _ready_cb(self, msg):
        with self.data_lock:
            self.current_product = msg.data

    def _lifted_cb(self, msg):
        with self.data_lock:
            self.last_lifted = msg.data

    def _done_cb(self, msg):
        with self.data_lock:
            self.last_completed = msg.data
            # The validated color-count topic from ConveyorManager is the
            # authoritative completion total; do not double-count this event.
            if self.current_product == msg.data:
                self.current_product = "-"

    def _failed_cb(self, msg):
        with self.data_lock:
            self.last_failed = msg.data
            self.conveyor_state = "FAULT"

    def _joint_cb(self, msg):
        now = time.monotonic() - self.start_time
        pmap = dict(zip(msg.name, msg.position))
        vmap = dict(zip(msg.name, msg.velocity)) if msg.velocity else {}
        with self.data_lock:
            self.joint_positions.update(pmap)
            self.joint_velocities.update(vmap)
            if self.home_positions is None and all(n in pmap for n in JOINT_NAMES):
                self.home_positions = [float(pmap[n]) for n in JOINT_NAMES]
            if all(n in pmap for n in JOINT_NAMES):
                self.time_history.append(now)
                for i, name in enumerate(JOINT_NAMES):
                    self.position_history[i].append(float(pmap[name]) * 180.0 / np.pi)
                    self.velocity_history[i].append(float(vmap.get(name, 0.0)))

    def _image_cb(self, msg):
        try:
            h, w = int(msg.height), int(msg.width)
            raw = np.frombuffer(msg.data, dtype=np.uint8)
            if msg.encoding == "rgb8":
                arr = raw.reshape((h, msg.step))[:, :w * 3].reshape((h, w, 3))
            elif msg.encoding == "bgr8":
                arr = raw.reshape((h, msg.step))[:, :w * 3].reshape((h, w, 3))[:, :, ::-1]
            elif msg.encoding == "rgba8":
                arr = raw.reshape((h, msg.step))[:, :w * 4].reshape((h, w, 4))[:, :, :3]
            elif msg.encoding == "bgra8":
                arr = raw.reshape((h, msg.step))[:, :w * 4].reshape((h, w, 4))[:, :, 2::-1]
            elif msg.encoding == "mono8":
                gray = raw.reshape((h, msg.step))[:, :w]
                arr = np.repeat(gray[:, :, None], 3, axis=2)
            else:
                return
            with self.data_lock:
                self.latest_image = np.ascontiguousarray(arr)
        except Exception as exc:
            self.get_logger().warning(f"Camera frame conversion failed: {exc}")

    def _zone1_cb(self, msg):
        with self.data_lock:
            self.zone1_speed = float(msg.twist.twist.linear.x)

    def _zone2_cb(self, msg):
        with self.data_lock:
            self.zone2_speed = float(msg.twist.twist.linear.x)

    def publish_command(self, command):
        msg = String()
        msg.data = command
        self.command_pub.publish(msg)

    def set_world_paused(self, paused):
        if self.world_client is None:
            return False, "ros_gz_interfaces/ControlWorld không khả dụng"
        if not self.world_client.service_is_ready():
            if not self.world_client.wait_for_service(timeout_sec=5.0):
                return False, "Không tìm thấy service Gazebo world control"
        req = ControlWorld.Request()
        req.world_control.pause = bool(paused)
        future = self.world_client.call_async(req)
        return True, future

    def send_joint_target(self, target, label="Manual"):
        if not self.move_group_client.wait_for_server(timeout_sec=0.2):
            self.last_robot_action = "MoveIt /move_action chưa sẵn sàng"
            return False
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = "ur_manipulator"
        req.num_planning_attempts = 2
        req.allowed_planning_time = 3.0
        req.max_velocity_scaling_factor = 0.12
        req.max_acceleration_scaling_factor = 0.10
        constraints = Constraints()
        for name, value in zip(JOINT_NAMES, target):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(value)
            jc.tolerance_above = 0.015
            jc.tolerance_below = 0.015
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        req.goal_constraints = [constraints]
        goal.planning_options.plan_only = False
        goal.planning_options.replan = False
        self.manual_goal_active = True
        self.last_robot_action = f"Đang lập kế hoạch: {label}"
        future = self.move_group_client.send_goal_async(goal)
        future.add_done_callback(self._manual_goal_response)
        return True

    def _manual_goal_response(self, future):
        try:
            handle = future.result()
            if not handle.accepted:
                self.manual_goal_active = False
                self.last_robot_action = "MoveIt từ chối lệnh"
                return
            result_future = handle.get_result_async()
            result_future.add_done_callback(self._manual_result)
        except Exception as exc:
            self.manual_goal_active = False
            self.last_robot_action = f"Lỗi MoveIt: {exc}"

    def _manual_result(self, future):
        try:
            result = future.result().result
            code = result.error_code.val
            self.last_robot_action = "Di chuyển hoàn tất" if code == 1 else f"MoveIt error_code={code}"
        except Exception as exc:
            self.last_robot_action = f"Lỗi kết quả MoveIt: {exc}"
        self.manual_goal_active = False

    def jog_joint(self, index, delta):
        with self.data_lock:
            current = dict(self.joint_positions)
        if not all(n in current for n in JOINT_NAMES):
            self.last_robot_action = "Chưa nhận đủ joint_states"
            return False
        target = [current[n] for n in JOINT_NAMES]
        target[index] += float(delta)
        return self.send_joint_target(target, f"{JOINT_LABELS[index]} {delta:+.3f} rad")

    def go_home(self):
        with self.data_lock:
            home = list(self.home_positions) if self.home_positions else None
        if home is None:
            self.last_robot_action = "Chưa ghi nhận được vị trí HOME ban đầu"
            return False
        return self.send_joint_target(home, "HOME ban đầu")

    def command_gripper(self, position):
        if not self.gripper_client.wait_for_server(timeout_sec=0.2):
            self.last_robot_action = "Gripper action server chưa sẵn sàng"
            return False
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = 35.0
        future = self.gripper_client.send_goal_async(goal)
        future.add_done_callback(
            lambda f: setattr(self, "last_robot_action",
                              "Lệnh gripper đã gửi" if f.result().accepted
                              else "Gripper từ chối lệnh"))
        return True

    def reset_tracking(self):
        with self.data_lock:
            self.joint_positions.clear()
            self.joint_velocities.clear()
            self.home_positions = None
            self.position_history = [deque(maxlen=360) for _ in range(6)]
            self.velocity_history = [deque(maxlen=360) for _ in range(6)]
            self.time_history.clear()
            self.latest_image = None
            self.conveyor_state = "CONNECTING"
            self.current_product = "-"
            self.last_lifted = "-"
            self.last_completed = "-"
            self.last_failed = "-"
            self.completed_count = 0
            self.classification_counts = {"RED": 0, "GREEN": 0, "BLUE": 0, "TOTAL": 0}
            self.zone1_speed = 0.0
            self.zone2_speed = 0.0
            self.manual_goal_active = False
            self.last_robot_action = "Đang khởi động lại mô phỏng"
        self.start_time = time.monotonic()

    def snapshot(self):
        with self.data_lock:
            return {
                "state": self.conveyor_state,
                "product": self.current_product,
                "lifted": self.last_lifted,
                "completed": self.last_completed,
                "failed": self.last_failed,
                "count": self.completed_count,
                "classification_counts": dict(self.classification_counts),
                "zone1": self.zone1_speed,
                "zone2": self.zone2_speed,
                "image": None if self.latest_image is None else self.latest_image.copy(),
                "positions": dict(self.joint_positions),
                "velocities": dict(self.joint_velocities),
                "times": list(self.time_history),
                "position_history": [list(x) for x in self.position_history],
                "velocity_history": [list(x) for x in self.velocity_history],
                "manual_action": self.last_robot_action,
                "manual_busy": self.manual_goal_active,
                "home_ready": self.home_positions is not None,
            }


class CameraDialog(QDialog):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Camera dây chuyền")
        self.resize(1100, 700)
        self.label = QLabel("Đang chờ hình ảnh camera...")
        self.label.setAlignment(Qt.AlignCenter)
        self.label.setStyleSheet("background:#050b14;color:#9fb0c8;")
        layout = QVBoxLayout(self)
        layout.addWidget(self.label)

    def set_frame(self, frame):
        if frame is None:
            return
        h, w, _ = frame.shape
        qimg = QImage(frame.data, w, h, 3 * w, QImage.Format_RGB888).copy()
        self.label.setPixmap(QPixmap.fromImage(qimg).scaled(
            self.label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))


class DashboardWindow(QMainWindow):
    def __init__(self, node, executor):
        super().__init__()
        self.node = node
        self.executor = executor
        self.sim_process = None
        self.sim_log = None
        self.mode = "AUTO"
        self.paused = False
        self._world_control_busy = False
        self.world_control_signals = WorldControlSignals(self)
        self.world_control_signals.completed.connect(self._world_control_finished)
        self.camera_dialog = None
        self.setWindowTitle("UR5e | HMI - Conveyor Sorting System")
        self.resize(1600, 980)
        self.setMinimumSize(1200, 760)
        self._build_ui()
        self._start_simulation()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(100)

    def _card(self, title, value="--"):
        frame = QFrame()
        frame.setObjectName("card")
        lay = QVBoxLayout(frame)
        t = QLabel(title)
        t.setObjectName("cardTitle")
        v = QLabel(value)
        v.setObjectName("cardValue")
        lay.addWidget(t)
        lay.addWidget(v)
        frame.value_label = v
        return frame

    def _button(self, text, color):
        b = QPushButton(text)
        b.setMinimumHeight(42)
        b.setStyleSheet(
            f"QPushButton{{background:{color};color:white;border:0;border-radius:7px;"
            "font-weight:700;padding:8px 14px;}"
            "QPushButton:hover{border:1px solid #e5e7eb;}"
            "QPushButton:disabled{background:#374151;color:#9ca3af;}")
        return b

    def _build_ui(self):
        self.setStyleSheet("""
            QMainWindow, QWidget { background:#0b1220; color:#e5edf8; font-family:'DejaVu Sans'; }
            QTabWidget::pane { border:1px solid #263449; border-radius:8px; }
            QTabBar::tab { background:#172235; color:#a9bad0; padding:11px 22px; margin-right:4px; }
            QTabBar::tab:selected { background:#243750; color:white; }
            QFrame#card { background:#142033; border:1px solid #263a54; border-radius:9px; }
            QLabel#cardTitle { color:#9eb0c8; font-size:12px; }
            QLabel#cardValue { color:#f8fafc; font-size:21px; font-weight:700; }
            QGroupBox { border:1px solid #30445f; border-radius:8px; margin-top:12px; padding:12px; font-weight:700; }
            QGroupBox::title { subcontrol-origin:margin; left:12px; padding:0 5px; color:#8fb7e8; }
            QComboBox { background:#1c2b40; border:1px solid #405673; padding:7px; border-radius:5px; }
        """)
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(16, 12, 16, 16)
        root.setSpacing(12)

        header = QHBoxLayout()
        title = QLabel("UR5e  |  HỆ THỐNG PHÂN LOẠI SẢN PHẨM")
        title.setFont(QFont("DejaVu Sans", 17, QFont.Bold))
        header.addWidget(title)
        header.addStretch()
        self.sim_label = QLabel("SIMULATION: STARTING")
        self.sim_label.setStyleSheet("color:#fbbf24;font-weight:700;")
        header.addWidget(self.sim_label)
        root.addLayout(header)

        controls = QHBoxLayout()
        self.start_btn = self._button("▶  START / RESUME", "#15803d")
        self.stop_btn = self._button("■  STOP FEEDING", "#b45309")
        self.pause_btn = self._button("Ⅱ  PAUSE", "#7c3aed")
        self.reset_btn = self._button("↻  RESET", "#1d4ed8")
        self.shutdown_btn = self._button("■  SHUTDOWN SIMULATION", "#b91c1c")
        self.start_btn.clicked.connect(self.start_resume)
        self.stop_btn.clicked.connect(self.stop_feeding)
        self.pause_btn.clicked.connect(self.pause_simulation)
        self.reset_btn.clicked.connect(self.reset_simulation)
        self.shutdown_btn.clicked.connect(self.shutdown_simulation)
        for b in (self.start_btn, self.stop_btn, self.pause_btn,
                  self.reset_btn, self.shutdown_btn):
            controls.addWidget(b)
        controls.addSpacing(16)
        controls.addWidget(QLabel("MODE"))
        self.auto_btn = self._button("AUTO", "#0369a1")
        self.manual_btn = self._button("MANUAL", "#475569")
        self.auto_btn.clicked.connect(self.select_auto)
        self.manual_btn.clicked.connect(self.select_manual)
        controls.addWidget(self.auto_btn)
        controls.addWidget(self.manual_btn)
        root.addLayout(controls)

        cards = QHBoxLayout()
        self.state_card = self._card("TRẠNG THÁI HỆ THỐNG", "CONNECTING")
        self.mode_card = self._card("CHẾ ĐỘ", "AUTO")
        self.count_card = self._card("TỔNG SẢN PHẨM ĐÃ PHÂN LOẠI", "0")
        self.zone1_card = self._card("ZONE 1 (m/s)", "0.00")
        self.zone2_card = self._card("ZONE 2 (m/s)", "0.00")
        self.product_card = self._card("PHÔI ĐANG CHỜ / XỬ LÝ", "-")
        for c in (self.state_card, self.mode_card, self.count_card,
                  self.zone1_card, self.zone2_card, self.product_card):
            cards.addWidget(c)
        root.addLayout(cards)

        classification_group = QGroupBox("THỐNG KÊ SẢN PHẨM ĐÃ PHÂN LOẠI THEO MÀU")
        classification_layout = QHBoxLayout(classification_group)
        self.classification_labels = {}
        for key, caption, color in (
            ("RED", "ĐỎ", "#f87171"),
            ("GREEN", "XANH LÁ", "#4ade80"),
            ("BLUE", "XANH DƯƠNG", "#60a5fa"),
        ):
            label = QLabel(f"{caption}: 0")
            label.setAlignment(Qt.AlignCenter)
            label.setStyleSheet(
                f"color:{color};font-size:18px;font-weight:700;"
                "background:#142033;border:1px solid #30445f;border-radius:7px;padding:8px;"
            )
            classification_layout.addWidget(label)
            self.classification_labels[key] = label
        root.addWidget(classification_group)

        self.tabs = QTabWidget()
        root.addWidget(self.tabs, 1)

        overview = QWidget()
        ov = QGridLayout(overview)
        camera_group = QGroupBox("CAMERA GIÁM SÁT")
        cam_lay = QVBoxLayout(camera_group)
        self.camera_label = QLabel("Đang chờ /camera/image_raw ...")
        self.camera_label.setAlignment(Qt.AlignCenter)
        self.camera_label.setMinimumSize(480, 300)
        self.camera_label.setStyleSheet("background:#050b14;border:1px solid #334155;color:#94a3b8;")
        cam_lay.addWidget(self.camera_label, 1)
        self.open_camera_btn = self._button("MỞ CAMERA TOÀN MÀN HÌNH", "#334155")
        self.open_camera_btn.clicked.connect(self.open_camera)
        cam_lay.addWidget(self.open_camera_btn)
        ov.addWidget(camera_group, 0, 0, 2, 1)

        chart_group = QGroupBox("ĐỒ THỊ CHUYỂN ĐỘNG ROBOT")
        chart_lay = QVBoxLayout(chart_group)
        self.chart_tabs = QTabWidget()
        self.position_plot = pg.PlotWidget()
        self.velocity_plot = pg.PlotWidget()
        # Industrial trend styling: restrained palette, readable axes, thicker
        # traces, stable ranges and a clean legend. Plot data and robot control
        # are unchanged.
        pg.setConfigOptions(antialias=True)
        trend_palette = ["#38bdf8", "#34d399", "#fbbf24", "#f472b6", "#a78bfa", "#fb923c"]
        for plot, title_text, ylabel in (
            (self.position_plot, "JOINT POSITION TREND", "Góc khớp (°)"),
            (self.velocity_plot, "JOINT VELOCITY TREND", "Vận tốc (rad/s)"),
        ):
            plot.setBackground("#08111f")
            plot.setTitle(title_text, color="#dbeafe", size="11pt")
            plot.showGrid(x=True, y=True, alpha=0.16)
            plot.setLabel("bottom", "Thời gian", units="s", **{"color": "#9fb3c8"})
            plot.setLabel("left", ylabel, **{"color": "#9fb3c8"})
            plot.getAxis("bottom").setPen(pg.mkPen("#52657d"))
            plot.getAxis("left").setPen(pg.mkPen("#52657d"))
            plot.getAxis("bottom").setTextPen(pg.mkPen("#a9bad0"))
            plot.getAxis("left").setTextPen(pg.mkPen("#a9bad0"))
            plot.getViewBox().setBorder(pg.mkPen("#26384f"))
            plot.addLegend(offset=(10, 10), labelTextColor="#dbeafe")
            plot.setDownsampling(auto=True, mode="peak")
            plot.setClipToView(True)
        self.position_curves = [
            self.position_plot.plot(
                name=JOINT_LABELS[i], pen=pg.mkPen(trend_palette[i], width=2.2))
            for i in range(6)
        ]
        self.velocity_curves = [
            self.velocity_plot.plot(
                name=JOINT_LABELS[i], pen=pg.mkPen(trend_palette[i], width=2.2))
            for i in range(6)
        ]
        self.chart_tabs.addTab(self.position_plot, "VỊ TRÍ KHỚP")
        self.chart_tabs.addTab(self.velocity_plot, "VẬN TỐC KHỚP")
        chart_lay.addWidget(self.chart_tabs)
        ov.addWidget(chart_group, 0, 1, 2, 1)

        event_group = QGroupBox("NHẬT KÝ VẬN HÀNH")
        event_lay = QGridLayout(event_group)
        self.event_labels = {}
        for row, (key, label) in enumerate([
            ("lifted", "Phôi đã nâng an toàn"),
            ("completed", "Phôi vừa phân loại"),
            ("failed", "Lỗi chu trình"),
            ("manual_action", "Lệnh điều khiển tay"),
        ]):
            event_lay.addWidget(QLabel(label), row, 0)
            val = QLabel("-")
            val.setStyleSheet("color:#93c5fd;font-weight:600;")
            event_lay.addWidget(val, row, 1)
            self.event_labels[key] = val
        ov.addWidget(event_group, 2, 0, 1, 2)
        self.tabs.addTab(overview, "TỔNG QUAN")

        manual = QWidget()
        ml = QVBoxLayout(manual)
        note = QLabel(
            "MANUAL: chọn MANUAL trước khi jog. Các lệnh khớp được gửi qua MoveIt "
            "để lập kế hoạch và kiểm tra va chạm; không điều khiển trực tiếp controller."
        )
        note.setWordWrap(True)
        note.setStyleSheet("color:#fbbf24;padding:8px;")
        ml.addWidget(note)
        joint_group = QGroupBox("ĐIỀU KHIỂN 6 KHỚP")
        jg = QGridLayout(joint_group)
        jg.addWidget(QLabel("Khớp"), 0, 0)
        jg.addWidget(QLabel("Vị trí hiện tại"), 0, 1)
        jg.addWidget(QLabel("Jog âm"), 0, 2)
        jg.addWidget(QLabel("Jog dương"), 0, 3)
        self.joint_value_labels = []
        for i, label in enumerate(JOINT_LABELS):
            jg.addWidget(QLabel(label), i + 1, 0)
            val = QLabel("-- °")
            self.joint_value_labels.append(val)
            jg.addWidget(val, i + 1, 1)
            minus = self._button("−", "#475569")
            plus = self._button("+", "#475569")
            minus.clicked.connect(lambda checked=False, idx=i: self.manual_jog(idx, -1))
            plus.clicked.connect(lambda checked=False, idx=i: self.manual_jog(idx, 1))
            jg.addWidget(minus, i + 1, 2)
            jg.addWidget(plus, i + 1, 3)
        jg.addWidget(QLabel("Bước jog"), 7, 0)
        self.step_combo = QComboBox()
        self.step_combo.addItem("1°", 1.0)
        self.step_combo.addItem("5°", 5.0)
        self.step_combo.addItem("10°", 10.0)
        jg.addWidget(self.step_combo, 7, 1)
        self.home_btn = self._button("⌂  VỀ HOME BAN ĐẦU", "#0369a1")
        self.home_btn.clicked.connect(self.manual_home)
        jg.addWidget(self.home_btn, 7, 2, 1, 2)
        ml.addWidget(joint_group)

        grip_group = QGroupBox("ĐIỀU KHIỂN GRIPPER")
        gl = QHBoxLayout(grip_group)
        self.grip_open_btn = self._button("OPEN", "#0f766e")
        self.grip_close_btn = self._button("CLOSE", "#9a3412")
        self.grip_open_btn.clicked.connect(lambda: self.manual_gripper(0.0))
        self.grip_close_btn.clicked.connect(lambda: self.manual_gripper(0.60))
        gl.addWidget(self.grip_open_btn)
        gl.addWidget(self.grip_close_btn)
        ml.addWidget(grip_group)
        ml.addStretch()
        self.tabs.addTab(manual, "MANUAL")

    def _start_simulation(self):
        if self.sim_process and self.sim_process.poll() is None:
            return
        log_path = os.path.expanduser("~/ur5e_dashboard_simulation.log")
        self.sim_log = open(log_path, "a", buffering=1)
        env = os.environ.copy()
        cmd = ["ros2", "launch", "ur5e_simulation", "simulation.launch.py"]
        try:
            self.sim_process = subprocess.Popen(
                cmd, stdout=self.sim_log, stderr=subprocess.STDOUT,
                env=env, start_new_session=True)
            self.sim_label.setText("SIMULATION: LAUNCHING")
        except Exception as exc:
            self.sim_label.setText(f"SIMULATION ERROR: {exc}")

    def _stop_simulation_process(self):
        proc = self.sim_process
        self.sim_process = None
        if proc is not None and proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGINT)
                proc.wait(timeout=12)
            except Exception:
                try:
                    os.killpg(proc.pid, signal.SIGTERM)
                    proc.wait(timeout=5)
                except Exception:
                    try:
                        proc.kill()
                    except Exception:
                        pass
        if self.sim_log:
            try:
                self.sim_log.close()
            except Exception:
                pass
            self.sim_log = None

    def _call_world_pause(self, paused):
        """Pause/resume Gazebo without blocking the Qt event loop."""
        if self._world_control_busy:
            return False

        if self.sim_process is None or self.sim_process.poll() is not None:
            self.sim_label.setText("SIMULATION: NOT RUNNING")
            return False

        self._world_control_busy = True
        self._sync_control_buttons()
        self.sim_label.setText(
            "SIMULATION: PAUSING..." if paused else "SIMULATION: RESUMING...")

        def worker():
            ok = False
            detail = ""
            try:
                client = self.node.world_client
                if client is not None and client.wait_for_service(timeout_sec=5.0):
                    req = ControlWorld.Request()
                    req.world_control.pause = bool(paused)
                    future = client.call_async(req)
                    completed = threading.Event()
                    future.add_done_callback(lambda _future: completed.set())
                    if not completed.wait(8.0):
                        raise TimeoutError("ROS ControlWorld response timed out")
                    response = future.result()
                    ok = bool(response.success)
                    detail = getattr(response, "status_message", "") or ""
                    if not ok and not detail:
                        detail = "ROS ControlWorld returned success=false"
                else:
                    detail = "ROS ControlWorld service not discovered"
            except Exception as exc:
                detail = f"ROS ControlWorld failed: {exc}"

            # Gazebo Transport fallback. A successful response is printed as
            # `data: true`; match whitespace, not a literal backslash sequence.
            if not ok:
                req_text = "pause: true" if paused else "pause: false"
                cmd = [
                    "gz", "service", "-s",
                    "/world/two_conveyor_test/control",
                    "--reqtype", "gz.msgs.WorldControl",
                    "--reptype", "gz.msgs.Boolean",
                    "--timeout", "4000", "--req", req_text,
                ]
                try:
                    proc = subprocess.run(
                        cmd, capture_output=True, text=True, timeout=6.0,
                        env=os.environ.copy(), check=False)
                    output = (proc.stdout or "") + (proc.stderr or "")
                    transport_ok = (
                        proc.returncode == 0
                        and re.search(r"data:\s*true", output, re.IGNORECASE) is not None
                    )
                    if transport_ok:
                        ok = True
                        detail = "Gazebo Transport fallback succeeded"
                    else:
                        detail = (detail + " | " + output.strip()).strip(" |")
                        if not output.strip():
                            detail += f" | gz service exit={proc.returncode}"
                except Exception as exc:
                    detail = (detail + f" | gz fallback failed: {exc}").strip(" |")

            self.world_control_signals.completed.emit(ok, detail, bool(paused))

        threading.Thread(target=worker, daemon=True).start()
        return True

    def _sync_control_buttons(self):
        """Centralize button enablement so refresh() cannot undo busy state."""
        process_alive = self.sim_process is not None and self.sim_process.poll() is None
        snap = self.node.snapshot()
        state = snap["state"]
        ready = state not in ("CONNECTING", "FAULT")
        busy = self._world_control_busy
        self.start_btn.setEnabled(process_alive and ready and not busy)
        self.stop_btn.setEnabled(
            process_alive and self.mode == "AUTO" and not busy
            and state not in ("CONNECTING", "FAULT", "STOPPED")
        )
        self.pause_btn.setEnabled(process_alive and not busy and not self.paused)

    def _world_control_finished(self, ok, detail, paused):
        self._world_control_busy = False
        if not ok:
            self.sim_label.setText("SIMULATION: WORLD CONTROL ERROR")
            self._sync_control_buttons()
            QMessageBox.warning(
                self, "Gazebo World Control",
                "Không thể thay đổi trạng thái mô phỏng.\\n\\n" + (detail or "Không có phản hồi.")
            )
            return

        self.paused = bool(paused)
        if self.paused:
            self.start_btn.setText("▶  RESUME")
            self.pause_btn.setText("Ⅱ  PAUSED")
            self.sim_label.setText("SIMULATION: PAUSED")
        else:
            self.start_btn.setText("▶  START")
            self.pause_btn.setText("Ⅱ  PAUSE")
            self.sim_label.setText("SIMULATION: RUNNING")
        self._sync_control_buttons()

    def start_resume(self):
        if self.sim_process is None or self.sim_process.poll() is not None:
            self._start_simulation()
            QMessageBox.information(
                self, "Simulation",
                "Đang khởi động mô phỏng. Chờ Gazebo và MoveIt sẵn sàng.")
            return

        if self._world_control_busy:
            return

        # START is sent independently of Gazebo World Control. A service
        # timeout must never suppress the conveyor manager's START command.
        if self.mode == "AUTO":
            self.node.publish_command("START")

        if self.paused:
            self._call_world_pause(False)
        else:
            self.start_btn.setText("▶  START")
            self.sim_label.setText("SIMULATION: RUNNING")

    def stop_feeding(self):
        """Graceful STOP: stop spawning; let in-flight products finish."""
        if self.sim_process is None or self.sim_process.poll() is not None:
            return
        if self.mode != "AUTO":
            QMessageBox.information(
                self, "STOP FEEDING",
                "Lệnh dừng cấp phôi chỉ áp dụng trong chế độ AUTO.")
            return

        self.node.publish_command("STOP")
        self.sim_label.setText(
            "STOP REQUESTED — đang hoàn tất các phôi hiện có")
        self._sync_control_buttons()

    def pause_simulation(self):
        if self.sim_process is None or self.sim_process.poll() is not None:
            return
        if not self._world_control_busy and not self.paused:
            self._call_world_pause(True)

    def reset_simulation(self):
        if self._world_control_busy:
            QMessageBox.information(
                self, "RESET",
                "Đang xử lý PAUSE/RESUME. Vui lòng đợi thao tác hoàn tất.")
            return
        answer = QMessageBox.question(
            self, "Xác nhận RESET",
            "RESET sẽ khởi động lại toàn bộ Gazebo, robot và băng tải; "
            "mọi phôi và trạng thái hiện tại sẽ bị xóa. Tiếp tục?",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if answer != QMessageBox.Yes:
            return
        self._stop_simulation_process()
        self.mode = "AUTO"
        self.paused = False
        self._world_control_busy = False
        self.start_btn.setText("▶  START / RESUME")
        self.pause_btn.setText("Ⅱ  PAUSE")
        self.node.reset_tracking()
        self._start_simulation()
        self.start_btn.setText("▶  START / RESUME")
        self.sim_label.setText("SIMULATION: RESETTING")

    def shutdown_simulation(self):
        answer = QMessageBox.question(
            self, "Xác nhận SHUTDOWN",
            "Tắt hoàn toàn Gazebo và tất cả node của mô phỏng?",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if answer == QMessageBox.Yes:
            self._stop_simulation_process()
            self.sim_label.setText("SIMULATION: SHUTDOWN")
            self.close()

    def select_auto(self):
        snap = self.node.snapshot()
        if snap["state"] not in ("IDLE", "AUTO_READY", "MANUAL", "STOPPED", "RUNNING"):
            QMessageBox.warning(self, "Không thể đổi chế độ",
                "Hãy hoàn tất chu trình đang chạy hoặc RESET trước khi đổi sang AUTO.")
            return
        self.node.publish_command("AUTO")
        self.mode = "AUTO"
        self.mode_card.value_label.setText("AUTO")
        self.sim_label.setText("AUTO READY — nhấn START để cấp phôi")

    def select_manual(self):
        snap = self.node.snapshot()
        if snap["state"] not in ("IDLE", "AUTO_READY", "MANUAL", "STOPPED", "RUNNING"):
            QMessageBox.warning(self, "Không thể đổi chế độ",
                "Không thể chuyển MANUAL khi robot đang xử lý phôi. Hãy chờ chu trình hoàn tất.")
            return
        self.node.publish_command("MANUAL")
        self.mode = "MANUAL"
        self.mode_card.value_label.setText("MANUAL")
        self.sim_label.setText("MANUAL MODE — conveyors stopped")

    def manual_jog(self, index, direction):
        if self.mode != "MANUAL" or self.paused:
            QMessageBox.warning(self, "Manual bị khóa",
                "Chọn MANUAL và bảo đảm mô phỏng đang chạy (không PAUSE) trước khi jog.")
            return
        if self.node.manual_goal_active:
            return
        step_deg = float(self.step_combo.currentData())
        self.node.jog_joint(index, direction * step_deg * np.pi / 180.0)

    def manual_home(self):
        if self.mode != "MANUAL" or self.paused:
            QMessageBox.warning(self, "Manual bị khóa", "Chọn MANUAL và RESUME trước khi về HOME.")
            return
        if not self.node.manual_goal_active:
            self.node.go_home()

    def manual_gripper(self, position):
        if self.node.manual_goal_active:
            return
        if self.mode != "MANUAL" or self.paused:
            QMessageBox.warning(self, "Manual bị khóa", "Chọn MANUAL và RESUME trước khi điều khiển gripper.")
            return
        self.node.command_gripper(position)

    def open_camera(self):
        self.camera_dialog = CameraDialog(self)
        self.camera_dialog.show()
        self.refresh()

    def refresh(self):
        snap = self.node.snapshot()
        state = snap["state"]
        self.state_card.value_label.setText(state)
        self.mode_card.value_label.setText(self.mode)
        self.count_card.value_label.setText(str(snap["count"]))
        color_counts = snap["classification_counts"]
        self.classification_labels["RED"].setText(f"ĐỎ: {color_counts['RED']}")
        self.classification_labels["GREEN"].setText(f"XANH LÁ: {color_counts['GREEN']}")
        self.classification_labels["BLUE"].setText(f"XANH DƯƠNG: {color_counts['BLUE']}")
        self.zone1_card.value_label.setText(f'{snap["zone1"]:.3f}')
        self.zone2_card.value_label.setText(f'{snap["zone2"]:.3f}')
        self.product_card.value_label.setText(snap["product"])
        self.event_labels["lifted"].setText(snap["lifted"])
        self.event_labels["completed"].setText(snap["completed"])
        self.event_labels["failed"].setText(snap["failed"])
        self.event_labels["manual_action"].setText(snap["manual_action"])
        for i, name in enumerate(JOINT_NAMES):
            val = snap["positions"].get(name)
            self.joint_value_labels[i].setText(
                "-- °" if val is None else f"{val * 180.0 / np.pi:.1f} °")
        t = snap["times"]
        if len(t) > 1:
            for i in range(6):
                self.position_curves[i].setData(t, snap["position_history"][i])
                self.velocity_curves[i].setData(t, snap["velocity_history"][i])
            # Keep the newest motion visible without altering the stored samples.
            self.position_plot.setXRange(max(t[-1] - 36.0, t[0]), t[-1] + 0.2, padding=0)
            self.velocity_plot.setXRange(max(t[-1] - 36.0, t[0]), t[-1] + 0.2, padding=0)
        frame = snap["image"]
        if frame is not None:
            h, w, _ = frame.shape
            qimg = QImage(frame.data, w, h, 3 * w, QImage.Format_RGB888).copy()
            self.camera_label.setPixmap(QPixmap.fromImage(qimg).scaled(
                self.camera_label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))
            if self.camera_dialog and self.camera_dialog.isVisible():
                self.camera_dialog.set_frame(frame)
        if self.sim_process and self.sim_process.poll() is not None:
            self.sim_label.setText("SIMULATION: PROCESS EXITED")
        self._sync_control_buttons()
        if self.mode == "MANUAL":
            enable = not self.paused and not snap["manual_busy"] and snap["home_ready"]
            for b in (self.home_btn, self.grip_open_btn, self.grip_close_btn):
                b.setEnabled(not self.paused)
            for child in self.findChildren(QPushButton):
                if child.text() in ("−", "+"):
                    child.setEnabled(not self.paused and not snap["manual_busy"])
        else:
            self.home_btn.setEnabled(False)
            self.grip_open_btn.setEnabled(False)
            self.grip_close_btn.setEnabled(False)
            for child in self.findChildren(QPushButton):
                if child.text() in ("−", "+"):
                    child.setEnabled(False)

    def closeEvent(self, event):
        self._stop_simulation_process()
        event.accept()


def main(args=None):
    rclpy.init(args=args)
    node = DashboardRosNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    app = QApplication(sys.argv)
    window = DashboardWindow(node, executor)
    window.show()
    try:
        code = app.exec_()
    finally:
        window._stop_simulation_process()
        executor.shutdown(timeout_sec=2.0)
        node.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=1.0)
    return code


if __name__ == "__main__":
    raise SystemExit(main())
