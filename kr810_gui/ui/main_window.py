"""Operator main window.

Layout (left → right):

    ┌ Header: name · Robot / KORD / MQTT chips · ĐIỀU KHIỂN toggle · DỪNG TÁC VỤ ┐
    │ Status column │        3D model        │ Tabs: Vận hành · Quy trình · …  │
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
    QButtonGroup,
    QCheckBox,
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

from ..config import (
    APP_NAME,
    MODEL_PATH,
    ROBOT_DESCRIPTION_PATH,
)
from ..visualization import RobotModelWidget
from .status_panel import build_status_panel, render_joint_positions, render_status
from .process_editor import ProcessEditor
from .run_panel import RunPanel
from .mqtt_panel import MqttPanel
from .history_panel import HistoryPanel
from .kinematics_panel import KinematicsPanel
from .manual_panel import ManualPanel
from .camera_pick_panel import CameraPickPanel
from ..settings.vision import VISION
from .cell_view import CameraView, CellView
from .vision_bridge import VisionController, chip_value
from .log_panel import LogPanel
from .widgets import ElidedLabel, StatusChip
from .theme import STYLE_SHEET, TOOL_COLUMN_PX, button, card, chip, install_vietnamese_dialog_buttons, label
from ..application.remote_commands import RemoteCommandHandler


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

    TAB_OPERATION, TAB_PROCESS, TAB_MANUAL, TAB_MQTT, TAB_HISTORY, TAB_KINEMATICS = range(6)

    def __init__(self, ros):
        super().__init__()
        self.ros = ros
        self.joint_labels = []
        self._completed_text = ""
        self.remote_commands = RemoteCommandHandler(
            self.ros,
            get_speed=self.get_speed,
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
        status_scroll = _scroll(build_status_panel(self, self.ros))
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
            self.chip_offline.setToolTip("Mọi thứ là giả lập, không có lệnh tới robot thật.")
            row.addWidget(self.chip_offline)
        row.addStretch(1)

        self.enable_toggle = QPushButton("ĐIỀU KHIỂN: TẮT")
        self.enable_toggle.setObjectName("EnableToggle")
        self.enable_toggle.setCheckable(True)
        self.enable_toggle.setCursor(Qt.PointingHandCursor)
        self.enable_toggle.setToolTip("Cho phép app gửi lệnh chuyển động. Không phải enable an toàn.")
        self.enable_toggle.toggled.connect(self._toggle_enable)
        row.addWidget(self.enable_toggle)

        abort_column = QVBoxLayout()
        abort_column.setSpacing(2)
        self.abort_button = button("DỪNG TÁC VỤ", "warning", "lg")
        self.abort_button.setMinimumWidth(144)
        self.abort_button.setToolTip("Chặn bước tiếp theo, dừng jog. Không phải E-STOP.")
        self.abort_button.clicked.connect(self.ros.request_abort)
        abort_column.addWidget(self.abort_button)
        abort_caption = label("Không phải E-STOP.", "Caption")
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
        self.tabs.setFixedWidth(TOOL_COLUMN_PX)
        self.process_editor = ProcessEditor(self.ros, self, on_saved=self._list_saved)
        self.run_panel = RunPanel(
            self.ros, self, open_list=self._open_list, open_warehouse=lambda: self.tabs.setCurrentIndex(self.TAB_MQTT),
            is_dirty=self.process_editor.dirty, log=self.add_log)
        # The operation tab scrolls internally and pins its action footer.
        self.tabs.addTab(self.run_panel, "Vận hành")
        self.tabs.addTab(_scroll(self.process_editor), "Quy trình")
        self.tabs.addTab(_scroll(self._build_manual_tab()), "Thủ công")
        self.mqtt_panel = MqttPanel(self.ros, self, on_warehouse_saved=self.run_panel.refresh_lists)
        self.remote_checkbox = self.mqtt_panel.remote_checkbox
        self.tabs.addTab(_scroll(self.mqtt_panel), "MQTT")
        self.history_panel = HistoryPanel(self.ros, self)
        self.tabs.addTab(_scroll(self.history_panel), "Lịch sử")
        # Read-only model information; no backend access.
        self.kinematics_panel = KinematicsPanel(ros=self.ros, parent=self)
        self.tabs.addTab(_scroll(self.kinematics_panel), "Động học")
        # Camera-centred pick (phase 1): only when KR810_CAMERA_PICK=1 on this backend.
        self.camera_pick_panel = None
        if getattr(self.ros, "camera_pick_enabled", False):
            self.camera_pick_panel = CameraPickPanel(self.ros, self, on_frame=self._show_camera_pick_frame)
            self.tabs.addTab(_scroll(self.camera_pick_panel.widget), "Camera gắp")
            QTimer.singleShot(0, self.ros.start_camera_pick_worker)
        self.tabs.currentChanged.connect(self._on_tab_changed)
        return self._with_tab_buttons()

    TABS_PER_ROW = 4

    def _with_tab_buttons(self):
        """Seven tab names do not fit in one tab bar of the column: two rows of buttons instead."""
        self.tabs.tabBar().hide()
        column = QWidget()
        column.setFixedWidth(TOOL_COLUMN_PX)
        layout = QVBoxLayout(column)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(6)
        grid = QGridLayout()
        grid.setSpacing(0)
        group = QButtonGroup(column)
        self.tab_buttons = []
        for index in range(self.tabs.count()):
            btn = QPushButton(self.tabs.tabText(index))
            btn.setObjectName("TabButton")
            btn.setCheckable(True)
            btn.setCursor(Qt.PointingHandCursor)
            btn.clicked.connect(lambda _=False, i=index: self.tabs.setCurrentIndex(i))
            group.addButton(btn)
            grid.addWidget(btn, index // self.TABS_PER_ROW, index % self.TABS_PER_ROW)
            self.tab_buttons.append(btn)
        for column_index in range(self.TABS_PER_ROW):
            grid.setColumnStretch(column_index, 1)
        self.tab_buttons[0].setChecked(True)
        layout.addLayout(grid)
        layout.addWidget(self.tabs, 1)
        return column

    def _open_list(self, name):
        self.process_editor.open(name)
        self.tabs.setCurrentIndex(self.TAB_PROCESS)

    def _list_saved(self, name):
        self.run_panel.refresh_lists()
        if name:
            self.run_panel.select(name)

    def _show_camera_pick_frame(self, image):
        self.camera_view.set_frame(image)
        self.camera_view.set_detections([])
        self.camera_view.set_source_status("Camera gắp · trực tiếp", "ok")
        self.cell_view.set_view("camera")

    def _on_tab_changed(self, index):
        self.tab_buttons[index].setChecked(True)
        if index == self.TAB_HISTORY:
            self.history_panel.refresh()

    def _build_manual_tab(self):
        self.manual_panel = ManualPanel(self.ros, request_home=self.request_home, parent=self)
        return self.manual_panel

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
            panel = getattr(self, "manual_panel", None)
            if panel is not None:
                panel.stop_jog_if_active()
        super().changeEvent(event)

    def _build_log_card(self):
        self.log_panel = LogPanel(self)
        self.log = self.log_panel.view  # compatibility: the QTextEdit
        self._append_log("Sẵn sàng. Bật ĐIỀU KHIỂN để chạy.")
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
        self.manual_panel.update_joints(pos)
        self.model_viewer.set_joint_positions(pos)

    @Slot(object)
    def update_status(self, status):
        render_status(self, status)
        self.run_panel.render(status)
        self.process_editor.render(status)
        self.manual_panel.render(status)
        if self.camera_pick_panel is not None:
            self.camera_pick_panel.render(status)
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
        """MoveJoint speed of HOME: the one chosen in the Vận hành tab."""
        return max(1.0, min(30.0, self.run_panel.joint_speed()))

    def request_home(self):
        self.ros.home(self.get_speed())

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

    @Slot(object)
    def handle_remote_command(self, payload):
        return self.remote_commands.handle(payload)
