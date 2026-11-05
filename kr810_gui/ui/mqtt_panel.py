"""MQTT tab: connection status and operator-selectable trigger/completion route.

The panel only collects text and delegates validation, persistence and
resubscription to ``RosNode.set_mqtt_flow_config``. It never publishes to a
real broker. Only with the offline backend (``python3 -m kr810_gui.offline``)
it shows a button that injects the trigger into the in-memory loopback broker.
"""

from PySide6.QtWidgets import (
    QCheckBox,
    QGridLayout,
    QHBoxLayout,
    QLineEdit,
    QMessageBox,
    QVBoxLayout,
    QWidget,
)

from ..mqtt.flow_config import default_flow_config
from ..settings.mqtt import MQTT_HOST, MQTT_PORT, MQTT_PREFIX
from .status_panel import process_is_busy
from .theme import button, card, label, set_state
from .widgets import StatusChip


class MqttPanel(QWidget):
    def __init__(self, ros, parent=None):
        super().__init__(parent)
        self.ros = ros
        self._locked = False

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)

        # --- Connection ----------------------------------------------------
        conn_card, conn = card("Kết nối broker")
        row = QHBoxLayout()
        self.conn_chip = StatusChip("Broker")
        self.conn_chip.set_value("Mất kết nối", "bad")
        row.addWidget(self.conn_chip)
        row.addStretch(1)
        conn.addLayout(row)
        self.offline = callable(getattr(ros, "simulate_trigger", None))
        if self.offline:
            conn.addWidget(label("Broker: nội bộ (giả lập offline, không có mạng)", "Muted"))
        else:
            conn.addWidget(label(f"Broker: {MQTT_HOST}:{MQTT_PORT}", "Muted"))
            conn.addWidget(
                label("Đổi broker trong file .env.local rồi khởi động lại ứng dụng.", "Hint", wrap=True)
            )
        layout.addWidget(conn_card)

        # --- Offline simulated ESP32 (offline backend only) --------------------
        if self.offline:
            sim_card, sim = card("Giả lập ESP32 (offline)")
            sim.addWidget(
                label(
                    "Gửi tin kích hoạt vào broker nội bộ, như khi cảm biến phát hiện vật. "
                    "Chỉ có tác dụng khi EXPORT/IMPORT đang chờ.",
                    "Hint",
                    wrap=True,
                )
            )
            self.simulate_button = button("Gửi tín hiệu kích hoạt", "primary")
            self.simulate_button.clicked.connect(lambda: self.ros.simulate_trigger())
            sim.addWidget(self.simulate_button)
            layout.addWidget(sim_card)

        # --- Route -----------------------------------------------------------
        route_card, route = card("Luồng tín hiệu EXPORT / IMPORT")
        route.addWidget(
            label(
                "Robot chỉ chạy khi nhận đúng tin kích hoạt (không retained) trong lúc "
                "EXPORT/IMPORT đang chờ. Chạy xong mới gửi tin hoàn tất.",
                "Hint",
                wrap=True,
            )
        )
        grid = QGridLayout()
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(6)
        grid.addWidget(label("① Nhận để BẮT ĐẦU", "SectionLabel"), 0, 0, 1, 2)
        grid.addWidget(label("Topic", "Muted"), 1, 0)
        self.trigger_topic = QLineEdit()
        grid.addWidget(self.trigger_topic, 1, 1)
        grid.addWidget(label("Nội dung", "Muted"), 2, 0)
        self.trigger_payload = QLineEdit()
        grid.addWidget(self.trigger_payload, 2, 1)

        grid.addWidget(label("② Gửi khi HOÀN TẤT", "SectionLabel"), 3, 0, 1, 2)
        grid.addWidget(label("Topic", "Muted"), 4, 0)
        self.done_topic = QLineEdit()
        grid.addWidget(self.done_topic, 4, 1)
        grid.addWidget(label("Nội dung", "Muted"), 5, 0)
        self.done_payload = QLineEdit()
        grid.addWidget(self.done_payload, 5, 1)
        grid.setColumnStretch(1, 1)
        route.addLayout(grid)

        for edit, placeholder in (
            (self.trigger_topic, "vd: MASTER"),
            (self.trigger_payload, "vd: CONVOFF"),
            (self.done_topic, "vd: MASTER"),
            (self.done_payload, "vd: CONVON"),
        ):
            edit.setPlaceholderText(placeholder)
            edit.setClearButtonEnabled(True)
            edit.textEdited.connect(self._mark_dirty)

        self.route_message = label("", "Banner", wrap=True)
        self.route_message.hide()
        route.addWidget(self.route_message)

        actions = QHBoxLayout()
        self.apply_button = button("Áp dụng && lưu", "primary")
        self.apply_button.clicked.connect(self.apply_route)
        self.default_button = button("Mặc định", "ghost")
        self.default_button.setToolTip("Điền lại MASTER = CONVOFF / MASTER = CONVON (chưa lưu)")
        self.default_button.clicked.connect(self.fill_defaults)
        actions.addWidget(self.apply_button, 1)
        actions.addWidget(self.default_button)
        route.addLayout(actions)
        route.addWidget(
            label(
                "Không dùng ký tự + hoặc #, không dùng topic "
                f"{MQTT_PREFIX}/… (dành cho trạng thái/lệnh của ứng dụng). "
                "Tin hoàn tất không được trùng tin kích hoạt trên cùng topic.",
                "Hint",
                wrap=True,
            )
        )
        layout.addWidget(route_card)

        # --- Remote commands ---------------------------------------------------
        remote_card, remote = card("Lệnh từ xa")
        self.remote_checkbox = QCheckBox("Cho phép lệnh qua MQTT")
        self.remote_checkbox.toggled.connect(self.ros.set_remote_enabled)
        remote.addWidget(self.remote_checkbox)
        remote.addWidget(
            label(
                f"Nhận trên {MQTT_PREFIX}/command (home, gripper, pick_place…). "
                "Lệnh status và abort luôn được nhận.",
                "Hint",
                wrap=True,
            )
        )
        layout.addWidget(remote_card)
        layout.addStretch(1)

        self.fill_from(self._current_config())

    # ------------------------------------------------------------------
    def _current_config(self):
        getter = getattr(self.ros, "get_mqtt_flow_config", None)
        return getter() if callable(getter) else default_flow_config()

    def fill_from(self, config):
        self.trigger_topic.setText(config.trigger_topic)
        self.trigger_payload.setText(config.trigger_payload)
        self.done_topic.setText(config.done_topic)
        self.done_payload.setText(config.done_payload)

    def fill_defaults(self):
        self.fill_from(default_flow_config())
        self._show_message("Đã điền giá trị mặc định. Nhấn “Áp dụng & lưu” để dùng.", "warn")

    def _mark_dirty(self, _text=""):
        self._show_message("Có thay đổi chưa lưu.", "warn")

    def _show_message(self, text, state):
        self.route_message.setText(text)
        set_state(self.route_message, state)
        self.route_message.show()

    def values(self):
        return {
            "trigger_topic": self.trigger_topic.text(),
            "trigger_payload": self.trigger_payload.text(),
            "done_topic": self.done_topic.text(),
            "done_payload": self.done_payload.text(),
        }

    def apply_route(self):
        data = self.values()
        answer = QMessageBox.question(
            self.window(),
            "Đổi luồng MQTT?",
            "Luồng mới:\n\n"
            f"  Nhận:  {data['trigger_topic'].strip()} = {data['trigger_payload'].strip()}\n"
            f"  Gửi:   {data['done_topic'].strip()} = {data['done_payload'].strip()}\n\n"
            "Từ lần EXPORT/IMPORT tiếp theo robot sẽ chờ tin nhận ở trên.",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if answer != QMessageBox.Yes:
            return
        ok, message = self.ros.set_mqtt_flow_config(data)
        if ok:
            self.fill_from(self._current_config())
            self._show_message(f"Đã lưu: {message}", "ok")
        else:
            self._show_message(f"Chưa lưu: {message}", "bad")

    def render_status(self, status):
        connected = bool(status.get("mqtt_connected"))
        self.conn_chip.set_value("Đã kết nối" if connected else "Mất kết nối", "ok" if connected else "bad")
        locked = process_is_busy(status)
        if locked != self._locked:
            self._locked = locked
            for widget in (
                self.trigger_topic,
                self.trigger_payload,
                self.done_topic,
                self.done_payload,
                self.apply_button,
                self.default_button,
            ):
                widget.setEnabled(not locked)
            self.apply_button.setToolTip(
                "Không đổi luồng khi đang có tác vụ hoặc EXPORT/IMPORT đang chờ." if locked else ""
            )
        remote = bool(status.get("remote_enabled"))
        if self.remote_checkbox.isChecked() != remote:
            previous = self.remote_checkbox.blockSignals(True)
            self.remote_checkbox.setChecked(remote)
            self.remote_checkbox.blockSignals(previous)
