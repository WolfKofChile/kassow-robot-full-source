"""Live robot/process status column and status rendering.

``render_status`` is the single place where a backend status dict is turned
into widget text/state. Every widget it touches is optional (``hasattr``
guarded) so panels can be built independently.
"""

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QGridLayout, QHBoxLayout, QMessageBox, QVBoxLayout, QWidget

from .connection import connection_chips
from .progress import describe_process_error
from .progress_panel import ProgressPanel
from .theme import button, card, label, set_state


IDLE_STATES = {"IDLE"}
DONE_STATES = {"DONE"}
FAULT_STATES = {"ERROR", "ABORTED"}
STOPPING_STATES = {"ABORT_REQUESTED"}
WAITING_STATES = {"MQTT_WAIT_CONVOFF"}
SETTLED_STATES = IDLE_STATES | DONE_STATES | FAULT_STATES

PROCESS_TEXT = {
    "IDLE": "Sẵn sàng",
    "DONE": "Hoàn tất",
    "ERROR": "Lỗi · cần RESET",
    "ABORTED": "Đã dừng · cần RESET",
    "ABORT_REQUESTED": "Đang dừng…",
    "MQTT_WAIT_CONVOFF": "Đang chờ cảm biến",
    "STARTING": "Đang kiểm tra",
    "MQTT_ROBOT_TASK": "Đang chạy",
}


def process_display(state):
    """Return ``(text, chip_state)`` for a backend process state."""
    state = str(state or "IDLE").upper()
    if state in IDLE_STATES:
        return PROCESS_TEXT["IDLE"], "idle"
    if state in DONE_STATES:
        return PROCESS_TEXT["DONE"], "ok"
    if state in FAULT_STATES:
        return PROCESS_TEXT[state], "bad"
    if state in STOPPING_STATES:
        return PROCESS_TEXT[state], "warn"
    if state in WAITING_STATES:
        return PROCESS_TEXT[state], "busy"
    return PROCESS_TEXT.get(state, "Đang chạy"), "busy"


def process_is_busy(status):
    state = str(status.get("process_state", "IDLE")).upper()
    return (
        state not in SETTLED_STATES
        or bool(status.get("motion_busy"))
        or bool(status.get("gripper_busy"))
        or bool(status.get("mqtt_flow_active"))
    )


def build_status_panel(owner, ros=None):
    """Left column: process state, joints, TCP and feedback details."""
    container = QWidget()
    container.setMinimumWidth(250)
    container.setMaximumWidth(300)
    layout = QVBoxLayout(container)
    layout.setContentsMargins(0, 0, 0, 0)
    layout.setSpacing(10)

    # --- Process ---------------------------------------------------------
    process_card, process_layout = card("Quy trình")
    owner.status_process = label("Sẵn sàng", "Pill")
    owner.status_process.setAlignment(Qt.AlignCenter)
    set_state(owner.status_process, "idle")
    owner.status_process_step = label("", "Muted")   # kept for its tooltip; no longer shown
    owner.status_banner = label("", "Banner", wrap=True)
    owner.status_banner.hide()
    owner.progress_panel = ProgressPanel()
    owner.progress_panel.cancel_wait.connect(lambda: ros.request_abort())
    # "The gripper may hold an item": blocks every run until the operator clears it.
    owner.holding_box = QWidget()
    holding = QVBoxLayout(owner.holding_box)
    holding.setContentsMargins(0, 0, 0, 0)
    holding.setSpacing(6)
    owner.holding_label = label("Có thể đang cầm vật. Lấy vật ra rồi xác nhận.", "Banner", wrap=True)
    set_state(owner.holding_label, "bad")
    owner.holding_button = button("Gripper đã trống", "warning", "sm")
    owner.holding_button.clicked.connect(lambda: _confirm_gripper_empty(owner, ros))
    holding.addWidget(owner.holding_label)
    holding.addWidget(owner.holding_button)
    owner.holding_box.hide()
    process_layout.addWidget(owner.status_process)
    owner.status_process_step.setParent(container)
    owner.status_process_step.hide()
    process_layout.addWidget(owner.status_banner)
    process_layout.addWidget(owner.holding_box)
    process_layout.addWidget(owner.progress_panel)
    layout.addWidget(process_card)

    # --- Joints ----------------------------------------------------------
    joint_card, joint_layout = card("Khớp (°)")
    grid = QGridLayout()
    grid.setHorizontalSpacing(10)
    grid.setVerticalSpacing(4)
    for index in range(7):
        name = label(f"J{index + 1}", "JointName")
        value = label("—", "Value")
        value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        owner.joint_labels.append(value)
        row, col = index % 4, (index // 4) * 2
        grid.addWidget(name, row, col)
        grid.addWidget(value, row, col + 1)
    grid.setColumnStretch(1, 1)
    grid.setColumnStretch(3, 1)
    joint_layout.addLayout(grid)
    layout.addWidget(joint_card)

    # --- TCP / feedback --------------------------------------------------
    tcp_card, tcp_layout = card("TCP · BASE (mm)")
    tcp_row = QHBoxLayout()
    owner.status_tcp_values = []
    for axis in ("X", "Y", "Z"):
        column = QVBoxLayout()
        column.setSpacing(0)
        column.addWidget(label(axis, "JointName"))
        value = label("—", "BigValue")
        owner.status_tcp_values.append(value)
        column.addWidget(value)
        tcp_row.addLayout(column)
    tcp_layout.addLayout(tcp_row)

    owner.status_source = label("Phản hồi khớp: —", "Muted", wrap=True)
    # Master Speed and robot mode moved to the header TP / ROS 2 chips.
    tcp_layout.addWidget(owner.status_source)
    owner.status_source.hide()               # shown only when the joint feedback is late
    layout.addWidget(tcp_card)
    layout.addStretch(1)
    return container


def _confirm_gripper_empty(owner, ros):
    answer = QMessageBox.question(
        owner, "Gripper đã trống?",
        "Bạn đã nhìn thấy gripper KHÔNG cầm vật nào?\n\n"
        "Lần chạy sau app mở gripper ngay từ đầu: nếu còn vật, vật sẽ rơi.",
        QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
    if answer == QMessageBox.Yes:
        ros.processes.confirm_gripper_empty()


def render_joint_positions(owner, positions):
    for index in range(min(7, len(positions), len(owner.joint_labels))):
        owner.joint_labels[index].setText(f"{float(positions[index]):+.2f}")


def _render_header(owner, status):
    for key, (text, state, tooltip) in connection_chips(status).items():
        widget = getattr(owner, f"chip_{key}", None)
        if widget is not None:
            widget.set_value(text, state, tooltip)
    if hasattr(owner, "enable_toggle"):
        enabled = bool(status.get("app_enabled"))
        if owner.enable_toggle.isChecked() != enabled:
            previous = owner.enable_toggle.blockSignals(True)
            owner.enable_toggle.setChecked(enabled)
            owner.enable_toggle.blockSignals(previous)
        owner.enable_toggle.setText(
            "ĐIỀU KHIỂN: BẬT" if enabled else "ĐIỀU KHIỂN: TẮT"
        )


def _render_process(owner, status):
    if not hasattr(owner, "status_process"):
        return
    state = str(status.get("process_state", "IDLE"))
    step = str(status.get("process_step", "") or "")
    error = str(status.get("process_error", "") or "")
    text, chip_state = process_display(state)
    owner.status_process.setText(text)
    owner.status_process.setToolTip(f"Trạng thái nội bộ: {state.upper()}")
    set_state(owner.status_process, chip_state)
    elapsed = float(status.get("process_elapsed_sec") or 0.0)
    upper = state.upper()
    if upper in IDLE_STATES:
        line = ""
    elif upper in SETTLED_STATES:
        line = f"{elapsed:.1f} s" if elapsed > 0.0 else ""
    elif upper in WAITING_STATES:
        line = ""
    else:
        line = f"{elapsed:.0f} s" if elapsed > 0.0 else ""
    owner.status_process.setText(f"{text} · {line}" if line else text)
    owner.status_process_step.setToolTip(step)
    if hasattr(owner, "progress_panel"):
        owner.progress_panel.render(status)
    if hasattr(owner, "holding_box"):
        # While a run is working the note is normal; the question comes when it is over.
        owner.holding_box.setVisible(bool((status.get("cell") or {}).get("holding")) and not process_is_busy(status))
        owner.holding_button.setEnabled(status.get("command_owner") is None)
    if hasattr(owner, "status_banner"):
        if error:
            # The workflow keeps its last event; it describes this error only if this run used MQTT.
            run = status.get("process_run") or {}
            flow_event = "" if run.get("now", True) else str(status.get("mqtt_flow_last_event") or "")
            headline, raw = describe_process_error(upper, step, error, flow_event)
            owner.status_banner.setText(headline)
            owner.status_banner.setToolTip(raw)
            set_state(owner.status_banner, chip_state if chip_state in ("bad", "warn") else "bad")
            owner.status_banner.show()
        elif getattr(owner, "_completed_text", "") and upper in DONE_STATES:
            owner.status_banner.setText(f"Hoàn tất: {owner._completed_text.removeprefix('Hoàn tất: ')}")
            owner.status_banner.setToolTip("")
            set_state(owner.status_banner, "ok")
            owner.status_banner.show()
        else:
            owner.status_banner.hide()


def _render_mqtt_panel(owner, status):
    if hasattr(owner, "mqtt_panel"):
        owner.mqtt_panel.render_status(status)


def _render_details(owner, status):
    if not hasattr(owner, "status_source"):
        return
    source = status.get("joint_source", "—")
    joint_age = status.get("joint_feedback_age")
    live = joint_age is not None and float(joint_age) < 0.35
    owner.status_source.setText(f"Phản hồi khớp trễ ({source})")
    owner.status_source.setVisible(not live)
    tcp = status.get("tcp_pos") or []
    if len(tcp) >= 3:
        for widget, value in zip(owner.status_tcp_values, tcp[:3]):
            widget.setText(f"{float(value):.1f}")


def render_status(owner, status):
    _render_header(owner, status)
    _render_process(owner, status)
    _render_mqtt_panel(owner, status)
    _render_details(owner, status)
