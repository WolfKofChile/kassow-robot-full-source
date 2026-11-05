"""Live robot/process status column and status rendering.

``render_status`` is the single place where a backend status dict is turned
into widget text/state. Every widget it touches is optional (``hasattr``
guarded) so panels can be built independently.
"""

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QGridLayout, QHBoxLayout, QVBoxLayout, QWidget

from .connection import connection_chips
from .progress import describe_process_error
from .progress_panel import ProgressPanel
from .theme import card, divider, label, repolish, set_state


IDLE_STATES = {"IDLE"}
DONE_STATES = {"DONE"}
FAULT_STATES = {"ERROR", "ABORTED"}
STOPPING_STATES = {"ABORT_REQUESTED"}
WAITING_STATES = {"MQTT_WAIT_CONVOFF"}
SETTLED_STATES = IDLE_STATES | DONE_STATES | FAULT_STATES

PROCESS_TEXT = {
    "IDLE": "Sẵn sàng",
    "DONE": "Hoàn tất",
    "ERROR": "Lỗi — cần RESET",
    "ABORTED": "Đã dừng — cần RESET",
    "ABORT_REQUESTED": "Đang dừng…",
    "MQTT_WAIT_CONVOFF": "Đang chờ tín hiệu MQTT",
    "STARTING": "Đang kiểm tra trước khi chạy",
    "MQTT_ROBOT_TASK": "Đã nhận tín hiệu — đang chạy",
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


def build_status_panel(owner, custom_speed):
    """Left column: process state, joints, TCP and feedback details."""
    container = QWidget()
    container.setMinimumWidth(250)
    container.setMaximumWidth(300)
    layout = QVBoxLayout(container)
    layout.setContentsMargins(0, 0, 0, 0)
    layout.setSpacing(10)

    # --- Process ---------------------------------------------------------
    process_card, process_layout = card("Trạng thái quy trình")
    owner.status_process = label("Sẵn sàng", "Pill")
    owner.status_process.setAlignment(Qt.AlignCenter)
    set_state(owner.status_process, "idle")
    owner.status_process_step = label("Chưa có tác vụ", "Muted", wrap=True)
    owner.status_banner = label("", "Banner", wrap=True)
    owner.status_banner.hide()
    owner.progress_panel = ProgressPanel()
    process_layout.addWidget(owner.status_process)
    process_layout.addWidget(owner.status_process_step)
    process_layout.addWidget(owner.status_banner)
    process_layout.addWidget(divider())
    process_layout.addWidget(owner.progress_panel)
    layout.addWidget(process_card)

    # --- Joints ----------------------------------------------------------
    joint_card, joint_layout = card("Vị trí khớp (độ)")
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
    tcp_card, tcp_layout = card("Đầu công cụ (TCP · BASE, mm)")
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
    tcp_layout.addWidget(divider())

    owner.status_source = label("Phản hồi khớp: —", "Muted", wrap=True)
    owner.status_speed = label(f"Tốc độ MoveJoint: {custom_speed:.1f} deg/s", "Muted")
    # Master Speed and robot mode moved to the header TP / ROS 2 chips.
    for widget in (owner.status_source, owner.status_speed):
        tcp_layout.addWidget(widget)
    layout.addWidget(tcp_card)
    layout.addStretch(1)
    return container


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
        line = "Chưa có tác vụ"
    elif upper in SETTLED_STATES:
        line = f"Tổng thời gian {elapsed:.1f} s" if elapsed > 0.0 else ""
    elif upper in WAITING_STATES:
        line = "Robot đứng yên cho tới khi nhận tín hiệu kích hoạt"
    else:
        line = f"Đã chạy {elapsed:.0f} s" if elapsed > 0.0 else "Đang bắt đầu…"
    owner.status_process_step.setText(line)
    owner.status_process_step.setToolTip(step)
    if hasattr(owner, "progress_panel"):
        owner.progress_panel.render(status, getattr(owner, "progress_direction_hint", "A_TO_B"))
    if hasattr(owner, "status_banner"):
        if error:
            panel = getattr(owner, "progress_panel", None)
            flow_event = (
                str(status.get("mqtt_flow_last_event") or "")
                if panel is not None and panel.mqtt_cycle else ""
            )
            headline, raw = describe_process_error(upper, step, error, flow_event)
            owner.status_banner.setText(headline)
            owner.status_banner.setToolTip(raw)
            set_state(owner.status_banner, chip_state if chip_state in ("bad", "warn") else "bad")
            owner.status_banner.show()
        elif getattr(owner, "_completed_text", ""):
            owner.status_banner.setText(f"Hoàn tất: {owner._completed_text.removeprefix('Hoàn tất: ')}")
            owner.status_banner.setToolTip("")
            set_state(owner.status_banner, "ok")
            owner.status_banner.show()
        else:
            owner.status_banner.hide()


def _render_operation(owner, status):
    if not hasattr(owner, "start_button"):
        return
    enabled = bool(status.get("app_enabled"))
    busy = process_is_busy(status)
    state = str(status.get("process_state", "IDLE")).upper()
    needs_reset = state in FAULT_STATES or state in STOPPING_STATES
    owner.start_button.setEnabled(enabled and not busy and not needs_reset)
    reset_button = getattr(owner, "reset_button", None)
    if reset_button is not None:
        # After an error/abort, RESET takes the start button's place and weight.
        variant, size = ("reset", "lg") if needs_reset else ("ghost", "sm")
        if reset_button.property("variant") != variant:
            reset_button.setProperty("variant", variant)
            reset_button.setProperty("size", size)
            reset_button.setMinimumHeight(46 if needs_reset else 0)
            reset_button.setText("RESET tác vụ  ·  xác nhận lỗi / dừng" if needs_reset else "RESET tác vụ")
            repolish(reset_button)
        owner.start_button.setVisible(not needs_reset)
    if hasattr(owner, "start_hint"):
        if not enabled:
            hint = "Bật ĐIỀU KHIỂN ở góc trên bên phải để bắt đầu."
        elif needs_reset:
            hint = "Tác vụ trước bị lỗi/dừng. Kiểm tra Teach Pendant rồi nhấn RESET."
        elif busy:
            hint = "Đang có tác vụ. Dùng DỪNG TÁC VỤ nếu cần."
        else:
            hint = "Sẵn sàng. Robot sẽ hỏi xác nhận trước khi chạy."
        owner.start_hint.setText(hint)

    if hasattr(owner, "phase1_mqtt_label"):
        flow_state = str(status.get("mqtt_flow_state", "IDLE")).upper()
        process = str(status.get("mqtt_flow_process", "")).upper()
        job = str(status.get("mqtt_flow_job_id", ""))
        last = str(status.get("mqtt_flow_last_event", ""))
        text = {
            "IDLE": "Luồng MQTT: chưa kích hoạt",
            "WAIT_CONVOFF": "Luồng MQTT: đang chờ tín hiệu kích hoạt…",
            "ROBOT_TASK": "Luồng MQTT: đã nhận tín hiệu, robot đang chạy",
            "DONE": "Luồng MQTT: hoàn tất, đã gửi tín hiệu kết thúc",
            "ERROR": "Luồng MQTT: lỗi",
            "ABORTED": "Luồng MQTT: đã hủy",
        }.get(flow_state, f"Luồng MQTT: {flow_state}")
        details = " · ".join(part for part in (process, job, last) if part)
        owner.phase1_mqtt_label.setText(text + (f"\n{details}" if details else ""))
        set_state(
            owner.phase1_mqtt_label,
            {"DONE": "ok", "ERROR": "bad", "ABORTED": "bad", "IDLE": "idle"}.get(flow_state, "busy"),
        )


def _render_mqtt_panel(owner, status):
    if hasattr(owner, "mqtt_panel"):
        owner.mqtt_panel.render_status(status)
    if hasattr(owner, "route_summary_label"):
        route = status.get("mqtt_route") or {}
        if route:
            owner.route_summary_label.setText(
                f"Chờ  {route.get('trigger_topic')} = {route.get('trigger_payload')}"
                f"   →   robot chạy   →   gửi  {route.get('done_topic')} = {route.get('done_payload')}"
            )


def _render_details(owner, status):
    if not hasattr(owner, "status_source"):
        return
    source = status.get("joint_source", "—")
    joint_age = status.get("joint_feedback_age")
    live = joint_age is not None and float(joint_age) < 0.35
    owner.status_source.setText(f"Phản hồi khớp: {source} · {'live' if live else 'trễ'}")
    tcp = status.get("tcp_pos") or []
    if len(tcp) >= 3:
        for widget, value in zip(owner.status_tcp_values, tcp[:3]):
            widget.setText(f"{float(value):.1f}")
        if hasattr(owner, "cart_pose_label"):
            owner.cart_pose_label.setText(
                f"Hiện tại:  X {float(tcp[0]):.1f}   Y {float(tcp[1]):.1f}   Z {float(tcp[2]):.1f} mm"
            )


def render_status(owner, status):
    _render_header(owner, status)
    _render_process(owner, status)
    _render_operation(owner, status)
    _render_mqtt_panel(owner, status)
    _render_details(owner, status)
