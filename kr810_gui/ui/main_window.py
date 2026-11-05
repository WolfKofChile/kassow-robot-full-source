"""Operator main window.

Layout (left → right):

    ┌ Header: name · Robot / KORD / MQTT chips · ĐIỀU KHIỂN toggle · DỪNG TÁC VỤ ┐
    │ Status column │        3D model        │ Tabs: Vận hành · Thủ công · MQTT │
    └──────────────────────────── Nhật ký ────────────────────────────────────┘

Every cross-thread update enters through a Qt signal. The window only
delegates: robot/process decisions stay in ``RosNode`` and application APIs.
"""

import os
import threading
from pathlib import Path

from PySide6.QtCore import QEvent, Qt, QTimer, Signal, Slot
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QDoubleSpinBox,
    QFileDialog,
    QGridLayout,
    QHBoxLayout,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from ..settings.motion import JOG_KEEPALIVE_MS
from ..config import (
    APP_NAME,
    DEFAULT_CARTESIAN_SPEED_MM_S,
    DEFAULT_CARTESIAN_STEP_MM,
    DEFAULT_MOTION_RATE,
    MODEL_PATH,
    ROBOT_DESCRIPTION_PATH,
)
from ..visualization import RobotModelWidget
from ..runtime.taught_points import TaughtPointRepository
from .teach_controls import CustomMotionDialog
from .status_panel import build_status_panel, render_joint_positions, render_status
from .process_controls import ProcessControls
from .mqtt_panel import MqttPanel
from .history_panel import HistoryPanel
from ..settings.vision import VISION
from .cell_view import CameraView, CellView
from .vision_bridge import VisionController, chip_value
from .log_panel import LogPanel
from .widgets import ElidedLabel, StatusChip
from .theme import STYLE_SHEET, button, card, chip, install_vietnamese_dialog_buttons, label
from ..application.remote_commands import RemoteCommandHandler


JOG_SPEED = 10.0


def _scroll(widget):
    area = QScrollArea()
    area.setWidgetResizable(True)
    area.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
    area.setWidget(widget)
    return area


class RobotGUI(QMainWindow):
    # Signals are used as the only cross-thread path into Qt widgets.
    completed_signal = Signal(str)
    log_signal = Signal(str)
    joint_update_signal = Signal(object)
    status_signal = Signal(object)
    remote_command_signal = Signal(object)
    model_bundle_signal = Signal(object)

    TAB_OPERATION, TAB_MANUAL, TAB_MQTT, TAB_HISTORY = range(4)

    def __init__(self, ros):
        super().__init__()
        self.ros = ros
        self.custom_speed = DEFAULT_MOTION_RATE
        self.joint_labels = []
        self.custom_dialog = None
        self.inspection_dialog = None
        self.pick_place_dialog = None
        self._completed_text = ""
        self.taught_points = TaughtPointRepository()
        self.process_controls = ProcessControls(self)
        self.remote_commands = RemoteCommandHandler(
            self.ros,
            get_speed=self.get_speed,
            ensure_taught_points=self._ensure_custom_points,
            get_taught_points=self._remote_taught_points,
            log=self.add_log,
        )

        self.completed_signal.connect(self.show_completed)
        self.log_signal.connect(self._append_log)
        self.joint_update_signal.connect(self.update_joint_position)
        self.status_signal.connect(self.update_status)
        self.remote_command_signal.connect(self.handle_remote_command)
        self.model_bundle_signal.connect(self._finish_model_bundle)

        self.setWindowTitle(APP_NAME)
        screen = QApplication.primaryScreen()
        if screen is not None:
            area = screen.availableGeometry()
            self.resize(
                min(1600, max(1180, int(area.width() * 0.96))),
                min(960, max(700, int(area.height() * 0.94))),
            )
        else:
            self.resize(1440, 860)
        self.setMinimumSize(1120, 680)
        self._apply_style()
        self._build_ui()

        # Model preparation stays off the GUI thread. Checked-in assets are
        # immutable; a development fallback bundle is prepared in user cache.
        QTimer.singleShot(800, self._prepare_model_automatically)

        # Observe-only vision: disabled unless KR810_VISION_SOURCE is set.
        self.vision = VisionController(self.camera_view, set_chip=self._set_camera_chip, log=self.add_log, parent=self)
        if VISION.enabled:
            QTimer.singleShot(0, lambda: self.start_vision(VISION))

    # ------------------------------------------------------------------
    # Vision (observe only)
    # ------------------------------------------------------------------
    def start_vision(self, config):
        started = self.vision.start(config)
        if started:
            self.cell_view.set_view("camera")
        return started

    COMPACT_HEADER_WIDTH = 1200

    def _compact_header(self):
        return self.width() < self.COMPACT_HEADER_WIDTH

    def _set_camera_chip(self, item):
        """``item`` is a VisionSnapshot or a ready (value, state, tooltip) tuple."""
        self._camera_chip_item = item
        value, state, tooltip = item if isinstance(item, tuple) else chip_value(item, self._compact_header())
        self.chip_camera.set_value(value, state, tooltip)
        self.chip_camera.show()

    def _apply_header_density(self):
        # Narrow windows (1120 px minimum) keep every chip readable without overlap:
        # the offline marker shortens and the Camera chip drops its "giả lập" word
        # (its warn colour, tooltip and the camera overlay still mark simulation).
        compact = self._compact_header()
        row = getattr(self, "_header_row", None)
        if row is not None:
            row.setSpacing(3 if compact else 6)
        for name in ("chip_ros", "chip_kord", "chip_mqtt", "chip_tp", "chip_camera"):
            chip_widget = getattr(self, name, None)
            if chip_widget is not None:
                chip_widget.set_compact(compact)
        offline = getattr(self, "chip_offline", None)
        if offline is not None:
            offline.setText("OFFLINE" if compact else "GIẢ LẬP OFFLINE")
        item = getattr(self, "_camera_chip_item", None)
        if item is not None:
            self._set_camera_chip(item)

    def closeEvent(self, event):
        self.vision.stop()
        super().closeEvent(event)

    def _apply_style(self):
        app = QApplication.instance()
        if app is not None:
            app.setStyleSheet(STYLE_SHEET)
            self._dialog_translator = install_vietnamese_dialog_buttons(app)
        else:
            self.setStyleSheet(STYLE_SHEET)

    # ------------------------------------------------------------------
    # Layout
    # ------------------------------------------------------------------
    def _build_ui(self):
        central = QWidget()
        central.setObjectName("Root")
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(12, 10, 12, 10)
        root.setSpacing(10)

        root.addWidget(self._build_header())

        body = QHBoxLayout()
        body.setSpacing(10)
        status_scroll = _scroll(build_status_panel(self, self.custom_speed))
        status_scroll.setMinimumWidth(262)
        status_scroll.setMaximumWidth(312)
        body.addWidget(status_scroll, 0)
        body.addWidget(self._build_model_card(), 1)
        body.addWidget(self._build_tabs(), 0)
        root.addLayout(body, 1)

        root.addWidget(self._build_log_card())

    def _build_header(self):
        header, layout = card(None, margins=(16, 10, 12, 10))
        header.setObjectName("Header")
        row = QHBoxLayout()
        row.setSpacing(6)
        self._header_row = row

        titles = QVBoxLayout()
        titles.setSpacing(0)
        titles.addWidget(label("KR810 Control", "AppTitle"))
        titles.addWidget(ElidedLabel("Kassow KR810 · OnRobot 3FG25 · Pick & Place A ↔ B", "AppSubtitle"))
        row.addLayout(titles, 1)
        row.addSpacing(12)

        self.chip_ros = StatusChip("ROS 2")
        self.chip_kord = StatusChip("KORD")
        self.chip_mqtt = StatusChip("MQTT")
        self.chip_tp = StatusChip("TP")
        self.chip_camera = StatusChip("Camera")
        self.chip_camera.hide()  # shown only once a vision source is configured
        for widget in (self.chip_ros, self.chip_kord, self.chip_mqtt, self.chip_tp, self.chip_camera):
            row.addWidget(widget)
        if str(getattr(self.ros, "backend_name", "")).upper().startswith("OFFLINE"):
            self.chip_offline = chip("GIẢ LẬP OFFLINE", "warn")
            self.chip_offline.setToolTip(
                "Robot, KORD và broker đều là giả lập trong máy. Không có lệnh nào tới robot thật."
            )
            row.addWidget(self.chip_offline)
        row.addStretch(1)

        self.enable_toggle = QPushButton("ĐIỀU KHIỂN: TẮT")
        self.enable_toggle.setObjectName("EnableToggle")
        self.enable_toggle.setCheckable(True)
        self.enable_toggle.setCursor(Qt.PointingHandCursor)
        self.enable_toggle.setToolTip(
            "Cổng phần mềm cho phép ứng dụng gửi lệnh chuyển động.\n"
            "Không phải enable an toàn của robot. Tắt sẽ dừng jog và chặn bước tiếp theo."
        )
        self.enable_toggle.toggled.connect(self._toggle_enable)
        row.addWidget(self.enable_toggle)

        abort_column = QVBoxLayout()
        abort_column.setSpacing(2)
        self.abort_button = button("DỪNG TÁC VỤ", "warning", "lg")
        self.abort_button.setMinimumWidth(144)
        self.abort_button.setToolTip(
            "Chặn mọi bước tiếp theo của tác vụ và dừng jog.\n"
            "KHÔNG phải dừng khẩn cấp — dùng nút E-STOP của robot khi nguy hiểm."
        )
        self.abort_button.clicked.connect(self.ros.request_abort)
        abort_column.addWidget(self.abort_button)
        abort_caption = label("Không phải E-STOP", "Caption")
        abort_caption.setAlignment(Qt.AlignCenter)
        abort_column.addWidget(abort_caption)
        row.addLayout(abort_column)
        layout.addLayout(row)
        return header

    def _build_model_card(self):
        model_card, layout = card("Khung cảnh trạm", spacing=8)
        self.cell_view = CellView(model_card)

        model_page = QWidget()
        page = QVBoxLayout(model_page)
        page.setContentsMargins(0, 0, 0, 0)
        page.setSpacing(6)
        self.model_viewer = RobotModelWidget(self)
        page.addWidget(self.model_viewer, 1)
        toolbar = QHBoxLayout()
        toolbar.setSpacing(6)
        for text, callback in (
            ("ISO", lambda: self.model_viewer.set_camera_view("iso")),
            ("Trước", lambda: self.model_viewer.set_camera_view("front")),
            ("Trên", lambda: self.model_viewer.set_camera_view("top")),
            ("Vừa khung", self.model_viewer.reset_camera),
        ):
            btn = button(text, "ghost", "sm")
            btn.clicked.connect(callback)
            toolbar.addWidget(btn)
        self.live_3d_check = QCheckBox("Trực tiếp")
        self.live_3d_check.setToolTip("Cập nhật mô hình 3D theo vị trí khớp thực tế")
        self.live_3d_check.setChecked(True)
        self.live_3d_check.toggled.connect(self.model_viewer.set_live_enabled)
        toolbar.addSpacing(8)
        toolbar.addWidget(self.live_3d_check)
        self.model_path_label = ElidedLabel("Đang chuẩn bị mô hình…", "Hint")
        self.model_path_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        toolbar.addWidget(self.model_path_label, 1)
        page.addLayout(toolbar)

        # Camera + YOLO slot: presentation only until a vision source is integrated.
        self.camera_view = CameraView()
        self.cell_view.add_view("model", "Mô hình 3D", model_page)
        self.cell_view.add_view("camera", "Camera", self.camera_view)
        layout.addWidget(self.cell_view, 1)
        return model_card

    def _build_tabs(self):
        self.tabs = QTabWidget()
        self.tabs.setDocumentMode(True)
        self.tabs.setFixedWidth(392)
        # The operation tab scrolls internally and pins its action footer.
        self.tabs.addTab(self.process_controls.build_panel(), "Vận hành")
        self.tabs.addTab(_scroll(self._build_manual_tab()), "Thủ công")
        self.mqtt_panel = MqttPanel(self.ros, self)
        self.remote_checkbox = self.mqtt_panel.remote_checkbox
        self.tabs.addTab(_scroll(self.mqtt_panel), "MQTT")
        self.history_panel = HistoryPanel(self.ros, self)
        self.tabs.addTab(_scroll(self.history_panel), "Lịch sử")
        self.tabs.currentChanged.connect(self._on_tab_changed)
        return self.tabs

    def _on_tab_changed(self, index):
        if index == self.TAB_HISTORY:
            self.history_panel.refresh()

    def _build_manual_tab(self):
        panel = QWidget(self)
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)

        # HOME + gripper --------------------------------------------------
        quick_card, quick = card("Thao tác nhanh")
        home_btn = button("Về HOME", "primary", "lg")
        home_btn.setToolTip("MoveJoint về HOME với tốc độ MoveJoint ở tab Vận hành.")
        home_btn.clicked.connect(self.request_home)
        quick.addWidget(home_btn)
        grip_row = QHBoxLayout()
        open_btn = button("Mở gripper")
        close_btn = button("Đóng gripper")
        open_btn.clicked.connect(self.ros.gripper_open)
        close_btn.clicked.connect(self.ros.gripper_close)
        grip_row.addWidget(open_btn)
        grip_row.addWidget(close_btn)
        quick.addLayout(grip_row)
        quick.addWidget(
            label("Lệnh gripper xong không đồng nghĩa đã kẹp được vật.", "Hint", wrap=True)
        )
        layout.addWidget(quick_card)

        # Jog --------------------------------------------------------------
        jog_card, jog = card("Jog khớp — nhấn giữ để chạy")
        grid = QGridLayout()
        grid.setHorizontalSpacing(6)
        grid.setVerticalSpacing(4)
        for i in range(7):
            row, col = i % 4, (i // 4) * 3
            grid.addWidget(label(f"J{i + 1}", "JointName"), row, col)
            minus = button("−")
            plus = button("+")
            for btn in (minus, plus):
                btn.setProperty("jog", "true")
                btn.setAutoRepeat(False)
            minus.pressed.connect(lambda j=i, b=minus: self._start_jog(j, -JOG_SPEED, b))
            minus.released.connect(self._stop_jog)
            plus.pressed.connect(lambda j=i, b=plus: self._start_jog(j, JOG_SPEED, b))
            plus.released.connect(self._stop_jog)
            grid.addWidget(minus, row, col + 1)
            grid.addWidget(plus, row, col + 2)
        jog.addLayout(grid)
        stop_jog = button("Dừng jog", "stop", "sm")
        stop_jog.clicked.connect(self._stop_jog)
        jog.addWidget(stop_jog)
        jog.addWidget(
            label("Nhả nút là dừng. Jog cũng tự dừng nếu giao diện không phản hồi.", "Hint", wrap=True)
        )
        # Dead-man keep-alive: refreshed only while a jog button is held.
        self._jog_timer = QTimer(self)
        self._jog_timer.setInterval(JOG_KEEPALIVE_MS)
        self._jog_timer.timeout.connect(self._jog_keepalive)
        self._jog_joint = None
        self._jog_button = None
        layout.addWidget(jog_card)

        # Cartesian step ----------------------------------------------------
        cart_card, cart = card("Dịch TCP theo bước (BASE)")
        self.cart_pose_label = label("Hiện tại:  X —   Y —   Z — mm", "Value")
        cart.addWidget(self.cart_pose_label)
        settings = QGridLayout()
        settings.setHorizontalSpacing(8)
        settings.addWidget(label("Bước", "Muted"), 0, 0)
        self.cart_step = QDoubleSpinBox()
        self.cart_step.setRange(0.5, 50.0)
        self.cart_step.setDecimals(1)
        self.cart_step.setSingleStep(0.5)
        self.cart_step.setValue(DEFAULT_CARTESIAN_STEP_MM)
        self.cart_step.setSuffix(" mm")
        settings.addWidget(self.cart_step, 0, 1)
        settings.addWidget(label("Tốc độ", "Muted"), 1, 0)
        self.cart_speed = QDoubleSpinBox()
        self.cart_speed.setRange(1.0, 100.0)
        self.cart_speed.setDecimals(1)
        self.cart_speed.setSingleStep(5.0)
        self.cart_speed.setValue(DEFAULT_CARTESIAN_SPEED_MM_S)
        self.cart_speed.setSuffix(" mm/s")
        settings.addWidget(self.cart_speed, 1, 1)
        settings.setColumnStretch(1, 1)
        cart.addLayout(settings)

        axes = QGridLayout()
        axes.setHorizontalSpacing(6)
        for col, (axis, neg, pos) in enumerate((
            ("X", (-1, 0, 0), (1, 0, 0)),
            ("Y", (0, -1, 0), (0, 1, 0)),
            ("Z", (0, 0, -1), (0, 0, 1)),
        )):
            axes.addWidget(label(axis, "JointName"), 0, col, Qt.AlignCenter)
            plus = button(f"{axis} +")
            minus = button(f"{axis} −")
            plus.clicked.connect(lambda _checked=False, d=pos: self._cartesian_step(*d))
            minus.clicked.connect(lambda _checked=False, d=neg: self._cartesian_step(*d))
            axes.addWidget(plus, 1, col)
            axes.addWidget(minus, 2, col)
        cart.addLayout(axes)
        layout.addWidget(cart_card)

        layout.addWidget(
            label("Mọi lệnh thủ công cần ĐIỀU KHIỂN bật và bị từ chối khi đang có tác vụ.", "Hint", wrap=True)
        )
        layout.addStretch(1)
        return panel

    # ------------------------------------------------------------------
    # Jog dead-man (keep-alive only while the button is physically held)
    # ------------------------------------------------------------------
    def _start_jog(self, joint, velocity, source_button=None):
        self._jog_joint = int(joint)
        self._jog_button = source_button
        self.ros.jog_joint(joint, velocity)
        self._jog_timer.start()

    def _jog_keepalive(self):
        # A missed release event must not keep the jog alive: the keep-alive
        # is only sent while the originating button is still held down.
        if self._jog_button is not None and not self._jog_button.isDown():
            self._stop_jog()
            return
        keepalive = getattr(self.ros, "jog_keepalive", None)
        if self._jog_joint is None or not callable(keepalive) or not keepalive(self._jog_joint):
            self._jog_timer.stop()

    def _stop_jog(self):
        self._jog_timer.stop()
        self._jog_joint = None
        self._jog_button = None
        self.ros.stop_jog()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._apply_header_density()
        # Short screens give the log's height to the panels until the operator chooses.
        panel = getattr(self, "log_panel", None)
        if panel is not None and not panel.user_toggled:
            panel.set_collapsed(self.height() < 800)

    def changeEvent(self, event):
        # Losing window focus while holding a jog button stops the jog.
        if event.type() == QEvent.ActivationChange and not self.isActiveWindow():
            if getattr(self, "_jog_joint", None) is not None:
                self._stop_jog()
        super().changeEvent(event)

    def _build_log_card(self):
        self.log_panel = LogPanel(self)
        self.log = self.log_panel.view  # compatibility: the QTextEdit
        self._append_log("Giao diện sẵn sàng. Lệnh chuyển động bị khóa cho tới khi bật ĐIỀU KHIỂN.")
        return self.log_panel

    # ------------------------------------------------------------------
    # Thread-safe GUI slots
    # ------------------------------------------------------------------
    def add_log(self, text):
        self.log_signal.emit(str(text))

    @Slot(str)
    def _append_log(self, text):
        self.log_panel.add(text)

    @Slot(object)
    def update_joint_position(self, pos):
        render_joint_positions(self, pos)
        self.model_viewer.set_joint_positions(pos)

    @Slot(object)
    def update_status(self, status):
        render_status(self, status)
        self.process_controls.render_readiness(status)
        # Refresh the history once when a cycle reaches a terminal phase.
        phase = status.get("process_phase")
        if phase != getattr(self, "_last_phase", None):
            self._last_phase = phase
            if phase in {"DONE", "ERROR", "ABORTED"} and self.tabs.currentIndex() == self.TAB_HISTORY:
                QTimer.singleShot(400, self.history_panel.refresh)

    def _toggle_enable(self, checked):
        self.ros.set_app_enabled(bool(checked))

    def show_operation_tab(self):
        self.tabs.setCurrentIndex(self.TAB_OPERATION)

    def get_speed(self):
        speed_widget = getattr(self, "phase1_speed", None)
        value = speed_widget.value() if speed_widget is not None else self.custom_speed
        return max(1.0, min(30.0, float(value)))

    def request_home(self):
        self.ros.home(self.get_speed())

    def set_speed(self, value):
        self.custom_speed = max(1.0, min(30.0, float(value)))
        speed_widget = getattr(self, "phase1_speed", None)
        if speed_widget is not None and float(speed_widget.value()) != self.custom_speed:
            previous = speed_widget.blockSignals(True)
            speed_widget.setValue(self.custom_speed)
            speed_widget.blockSignals(previous)
        self.status_speed.setText(f"Tốc độ MoveJoint: {self.custom_speed:.1f} deg/s")

    @Slot(str)
    def show_completed(self, text):
        # Non-blocking: shown in the status column instead of a modal popup,
        # so a completed cycle never freezes the operator screen.
        self._completed_text = f"Hoàn tất: {text}"
        self._append_log(f"✓ {text}")

    # ------------------------------------------------------------------
    # 3D model
    # ------------------------------------------------------------------
    def _prepare_model_automatically(self):
        if self.model_viewer.has_bundled_model():
            try:
                info = self.model_viewer.load_robot_description(
                    self.model_viewer.bundled_model_path()
                )
                self._show_model_info(info, portable=True)
                self.add_log("✓ Đã nạp mô hình KR810 đi kèm")
                return
            except Exception as exc:
                self.add_log(f"Nạp mô hình đi kèm thất bại; dựng lại từ workspace: {exc}")

        self.model_path_label.setText("Đang chuẩn bị mô hình từ workspace…")
        self.bundle_robot_model()

    def _show_model_info(self, info, portable=False):
        missing = len(info.get("missing_meshes", []))
        kind = "Đi kèm" if portable else "Workspace"
        text = f"{kind} · {info['links']} link · {info['actuated_joints']} khớp"
        if missing:
            text += f" · thiếu {missing} mesh"
        self.model_path_label.setText(text)

    def auto_load_robot_model(self):
        self.model_path_label.setText("Đang nạp mô hình KR810…")
        self.add_log("3D: đang nạp mô tả KR810 từ workspace…")
        try:
            if ROBOT_DESCRIPTION_PATH and Path(ROBOT_DESCRIPTION_PATH).expanduser().exists():
                info = self.model_viewer.load_robot_description(ROBOT_DESCRIPTION_PATH)
            else:
                info = self.model_viewer.auto_discover_and_load()
            missing = len(info.get("missing_meshes", []))
            self._show_model_info(info, portable=False)
            self.add_log(f"✓ Đã nạp mô hình KR810: {info['path']}")
            if missing:
                self.add_log(f"3D: {missing} mesh không tìm thấy")
        except Exception as exc:
            # A 3D failure must not prevent ROS control from working.
            self.model_path_label.setText("Không nạp được mô hình 3D")
            self.add_log(f"3D: {exc}")
            if MODEL_PATH and Path(MODEL_PATH).expanduser().exists():
                try:
                    self._load_model_path(MODEL_PATH)
                except Exception as mesh_exc:
                    self.add_log(f"Nạp mesh tĩnh thất bại: {mesh_exc}")

    def bundle_robot_model(self):
        if getattr(self, "_bundle_running", False):
            return
        self._bundle_running = True
        self.add_log("3D: đang tạo bản mô hình trong cache người dùng…")

        def worker():
            try:
                info = self.model_viewer.bundle_workspace_model()
                self.model_bundle_signal.emit({"ok": True, "info": info})
            except Exception as exc:
                self.model_bundle_signal.emit({"ok": False, "error": f"{type(exc).__name__}: {exc}"})

        threading.Thread(target=worker, daemon=True, name="model-bundle-worker").start()

    @Slot(object)
    def _finish_model_bundle(self, result):
        self._bundle_running = False
        if not result.get("ok"):
            error = result.get("error", "unknown error")
            self.add_log(f"✗ Tạo bản mô hình thất bại: {error}")
            self.model_path_label.setText("Đang nạp mô hình workspace…")
            QTimer.singleShot(100, self.auto_load_robot_model)
            return

        info = result["info"]
        size_mb = float(info.get("bytes", 0)) / (1024.0 * 1024.0)
        self.add_log(
            f"✓ Đã tạo mô hình: {info['path']} · {info['files']} mesh · {size_mb:.1f} MB"
        )
        try:
            loaded = self.model_viewer.load_robot_description(info["path"])
            self._show_model_info(loaded, portable=True)
        except Exception as exc:
            self.add_log(f"Đã tạo mô hình nhưng không nạp được: {exc}")

    def load_robot_description_dialog(self):
        file_path, _ = QFileDialog.getOpenFileName(
            self,
            "Nạp KR810 URDF / Xacro",
            os.path.expanduser("~/kassow_ws/src"),
            "Robot description (*.urdf *.xacro);;All files (*)",
        )
        if not file_path:
            return
        try:
            info = self.model_viewer.load_robot_description(file_path)
            self._show_model_info(info, portable=False)
            self.add_log(f"✓ Đã nạp mô hình: {info['path']}")
        except Exception as exc:
            QMessageBox.critical(self, "Lỗi mô hình robot", str(exc))

    def load_model_dialog(self):
        file_path, _ = QFileDialog.getOpenFileName(
            self,
            "Nạp mesh 3D tĩnh",
            os.path.expanduser("~"),
            "3D Mesh (*.stl *.obj *.ply *.vtk);;All files (*)",
        )
        if file_path:
            try:
                self._load_model_path(file_path)
            except Exception as exc:
                QMessageBox.critical(self, "Lỗi nạp mô hình", str(exc))

    def _load_model_path(self, file_path):
        loaded = self.model_viewer.load_model(file_path)
        self.model_path_label.setText("Mesh tĩnh (không có chuyển động khớp)")
        self.add_log(f"Đã nạp mesh tĩnh: {loaded}")

    def _cartesian_step(self, sx, sy, sz):
        step = float(self.cart_step.value())
        speed = float(self.cart_speed.value())
        self.ros.cartesian_step(
            dx_mm=float(sx) * step,
            dy_mm=float(sy) * step,
            dz_mm=float(sz) * step,
            speed_mm_s=speed,
        )

    # ------------------------------------------------------------------
    # Phase 1 taught-point persistence
    # ------------------------------------------------------------------
    def load_phase1_points(self):
        try:
            return self.taught_points.load_optional()
        except Exception as exc:
            self.add_log(f"Không đọc được file điểm dạy: {exc}")
            return {}

    def save_phase1_points(
        self, point_a=None, point_b=None, speed=None, ready_a=None, ready_b=None,
        point_a_tcp=None, point_b_tcp=None,
        point_a_prime=None, point_b_prime=None,
        point_a_prime_tcp=None, point_b_prime_tcp=None,
        ready_a_prime=None, ready_b_prime=None,
        cartesian_speed_mm_s=None,
    ):
        """Persist the four taught station/approach poses (A', A, B', B)."""
        try:
            self.taught_points.update(
                point_a=point_a,
                point_b=point_b,
                speed=speed,
                ready_a=ready_a,
                ready_b=ready_b,
                point_a_tcp=point_a_tcp,
                point_b_tcp=point_b_tcp,
                point_a_prime=point_a_prime,
                point_b_prime=point_b_prime,
                point_a_prime_tcp=point_a_prime_tcp,
                point_b_prime_tcp=point_b_prime_tcp,
                ready_a_prime=ready_a_prime,
                ready_b_prime=ready_b_prime,
                cartesian_speed_mm_s=cartesian_speed_mm_s,
            )
            return True
        except Exception as exc:
            self.add_log(f"Không lưu được file điểm dạy: {exc}")
            return False

    # ------------------------------------------------------------------
    # Dialogs / programs
    # ------------------------------------------------------------------
    def open_custom(self):
        if self.custom_dialog is None:
            self.custom_dialog = CustomMotionDialog(self.ros, self)
        self.custom_dialog.show()
        self.custom_dialog.raise_()
        self.custom_dialog.activateWindow()

    def open_inspection(self):
        """Compatibility: gripper controls now live in the manual tab."""
        self.tabs.setCurrentIndex(self.TAB_MANUAL)

    def open_pick_place(self):
        return self.process_controls.open_pick_place()

    def _ensure_custom_points(self):
        return self.process_controls._ensure_custom_points()

    def _refresh_phase1_ready_label(self):
        return self.process_controls._refresh_phase1_ready_label()

    def _validate_vertical_pair(self, low_name, low_tcp, high_name, high_tcp):
        return self.process_controls._validate_vertical_pair(
            low_name, low_tcp, high_name, high_tcp
        )

    def start_pick_place(self, reverse=False, mqtt_process=False):
        return self.process_controls.start_pick_place(reverse, mqtt_process)

    @Slot(object)
    def handle_remote_command(self, payload):
        return self.remote_commands.handle(payload)

    def _remote_taught_points(self):
        return {
            "point_a": self.custom_dialog.get_point_a(),
            "point_b": self.custom_dialog.get_point_b(),
            "point_a_prime": self.custom_dialog.get_point_a_prime(),
            "point_b_prime": self.custom_dialog.get_point_b_prime(),
            "point_a_tcp": self.custom_dialog.point_a_tcp,
            "point_b_tcp": self.custom_dialog.point_b_tcp,
            "point_a_prime_tcp": self.custom_dialog.point_a_prime_tcp,
            "point_b_prime_tcp": self.custom_dialog.point_b_prime_tcp,
        }
