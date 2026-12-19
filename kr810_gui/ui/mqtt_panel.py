"""MQTT tab: broker address, test send, warehouse commands (Kho), trigger/completion route.

The panel only collects text; validation, persistence, reconnect and publishing
are decided by the application core (``set_mqtt_broker``, ``mqtt_test_publish``,
``set_mqtt_flow_config``), which refuses them while a process is busy. Only with
the offline backend it shows a button that injects the simulated ESP32 trigger.
"""

import time
from collections import deque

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
from .warehouse_panel import WarehousePanel
from .status_panel import process_is_busy
from .theme import button, card, label, set_state
from .widgets import StatusChip


class MqttPanel(QWidget):
    def __init__(self, ros, parent=None, on_warehouse_saved=None):
        super().__init__(parent)
        self.ros = ros
        self._locked = False

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)

        # --- Connection ----------------------------------------------------
        conn_card, conn = card("Broker")
        row = QHBoxLayout()
        self.conn_chip = StatusChip("Broker")
        self.conn_chip.set_value("Mất kết nối", "bad")
        row.addWidget(self.conn_chip)
        self.offline = callable(getattr(ros, "simulate_trigger", None))
        self._broker_dirty = False
        self.broker_host = QLineEdit("nội bộ (giả lập)" if self.offline else MQTT_HOST)
        self.broker_host.setPlaceholderText("IP broker")
        self.broker_port = QLineEdit("" if self.offline else str(MQTT_PORT))
        self.broker_port.setPlaceholderText("1883")
        self.broker_port.setMaximumWidth(70)
        self.connect_button = button("Kết nối", "primary")
        self.connect_button.clicked.connect(self.connect_broker)
        row.addWidget(label("IP", "Muted"))
        row.addWidget(self.broker_host, 1)
        row.addWidget(label("Port", "Muted"))
        row.addWidget(self.broker_port)
        row.addWidget(self.connect_button)
        conn.addLayout(row)
        if self.offline:
            self.broker_host.setReadOnly(True)
            self.broker_port.setReadOnly(True)
            self.connect_button.hide()
        else:
            for edit in (self.broker_host, self.broker_port):
                edit.textEdited.connect(self._mark_broker_dirty)
        self.broker_message = label("", "Banner", wrap=True)
        self.broker_message.hide()
        conn.addWidget(self.broker_message)
        layout.addWidget(conn_card)

        # --- Test send (conveyor test) --------------------------------------
        send_card, send = card("Gửi MQTT thử")
        send_row = QHBoxLayout()
        self.send_topic = QLineEdit()
        self.send_topic.setPlaceholderText("Topic")
        self.send_payload = QLineEdit()
        self.send_payload.setPlaceholderText("Nội dung")
        self.send_payload.returnPressed.connect(self.send_test)
        self.send_button = button("Gửi", "primary")
        self.send_button.clicked.connect(self.send_test)
        send_row.addWidget(self.send_topic, 1)
        send_row.addWidget(self.send_payload, 1)
        send_row.addWidget(self.send_button)
        send.addLayout(send_row)
        quick_row = QHBoxLayout()
        self.quick_on_button = button("CONVON", "ghost")
        self.quick_on_button.clicked.connect(lambda: self._fill_send(*self._quick_route(done=True)))
        self.quick_off_button = button("CONVOFF", "ghost")
        self.quick_off_button.clicked.connect(lambda: self._fill_send(*self._quick_route(done=False)))
        quick_row.addWidget(self.quick_on_button)
        quick_row.addWidget(self.quick_off_button)
        quick_row.addStretch(1)
        send.addLayout(quick_row)
        self._history = deque(maxlen=5)
        self.send_history = label("", "Muted")
        send.addWidget(self.send_history)
        layout.addWidget(send_card)

        # --- Offline simulated ESP32 (offline backend only) --------------------
        if self.offline:
            sim_card, sim = card("Giả lập ESP32 (offline)")
            self.simulate_button = button("Gửi tín hiệu kích hoạt", "primary")
            self.simulate_button.clicked.connect(lambda: self.ros.simulate_trigger())
            sim.addWidget(self.simulate_button)
            layout.addWidget(sim_card)

        # --- Warehouse commands ---------------------------------------------
        self.warehouse_panel = None
        if getattr(ros, "processes", None) is not None:
            self.warehouse_panel = WarehousePanel(ros, self, on_saved=on_warehouse_saved)
            layout.addWidget(self.warehouse_panel.frame)

        # --- Route -----------------------------------------------------------
        route_card, route = card("Tín hiệu băng tải")
        grid = QGridLayout()
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(6)
        grid.addWidget(label("Nhận khi băng tải ĐÃ DỪNG", "SectionLabel"), 0, 0, 1, 2)
        grid.addWidget(label("Topic", "Muted"), 1, 0)
        self.trigger_topic = QLineEdit()
        grid.addWidget(self.trigger_topic, 1, 1)
        grid.addWidget(label("Nội dung", "Muted"), 2, 0)
        self.trigger_payload = QLineEdit()
        grid.addWidget(self.trigger_payload, 2, 1)

        grid.addWidget(label("Gửi để băng tải CHẠY TIẾP", "SectionLabel"), 3, 0, 1, 2)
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
        self.default_button.clicked.connect(self.fill_defaults)
        actions.addWidget(self.apply_button, 1)
        actions.addWidget(self.default_button)
        route.addLayout(actions)
        layout.addWidget(route_card)

        # --- Remote commands ---------------------------------------------------
        remote_card, remote = card("Lệnh từ xa")
        self.remote_checkbox = QCheckBox("Cho phép lệnh qua MQTT")
        self.remote_checkbox.setToolTip(f"Topic {MQTT_PREFIX}/command")
        self.remote_checkbox.toggled.connect(self.ros.set_remote_enabled)
        remote.addWidget(self.remote_checkbox)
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
        self.quick_on_button.setText(config.done_payload)
        self.quick_off_button.setText(config.trigger_payload)

    def fill_defaults(self):
        self.fill_from(default_flow_config())
        self._show_message("Đã điền mặc định, chưa lưu.", "warn")

    def _mark_dirty(self, _text=""):
        self._show_message("Có thay đổi chưa lưu.", "warn")

    def _show_message(self, text, state):
        self.route_message.setText(text)
        set_state(self.route_message, state)
        self.route_message.show()

    # --- broker -----------------------------------------------------------
    def _mark_broker_dirty(self, _text=""):
        self._broker_dirty = True

    def connect_broker(self):
        host, port = self.broker_host.text().strip(), self.broker_port.text().strip()
        answer = QMessageBox.question(
            self.window(), "Đổi broker?", f"Kết nối tới {host}:{port}?",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
        )
        if answer != QMessageBox.Yes:
            return
        ok, message = self.ros.set_mqtt_broker(host, port)
        if ok:
            self._broker_dirty = False
            text, state = f"Đang kết nối tới {message}", "ok"
        else:
            text, state = f"Không đổi: {message}", "bad"
        self.broker_message.setText(text)
        set_state(self.broker_message, state)
        self.broker_message.show()

    # --- test send --------------------------------------------------------
    def _quick_route(self, done):
        config = self._current_config()
        return (config.done_topic, config.done_payload) if done else (config.trigger_topic, config.trigger_payload)

    def _fill_send(self, topic, payload):
        self.send_topic.setText(topic)
        self.send_payload.setText(payload)

    def send_test(self):
        if not self.send_button.isEnabled():
            return
        ok, message = self.ros.mqtt_test_publish(self.send_topic.text(), self.send_payload.text())
        stamp = time.strftime("%H:%M:%S")
        self._history.appendleft(f"{stamp}  {message}  {'✓' if ok else '✗'}")
        self.send_history.setText("\n".join(self._history))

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
            f"  Nhận:  {data['trigger_topic'].strip()} = {data['trigger_payload'].strip()}\n"
            f"  Gửi:   {data['done_topic'].strip()} = {data['done_payload'].strip()}\n\n"
            "Lưu?",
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
        if not self.offline and not self._broker_dirty and status.get("mqtt_host"):
            self.broker_host.setText(str(status["mqtt_host"]))
            self.broker_port.setText(str(status.get("mqtt_port", "")))
        locked = process_is_busy(status)
        if locked != self._locked:
            self._locked = locked
            if self.warehouse_panel is not None:
                self.warehouse_panel.set_locked(locked)
            for widget in (
                self.trigger_topic,
                self.trigger_payload,
                self.done_topic,
                self.done_payload,
                self.apply_button,
                self.default_button,
                self.connect_button,
                self.send_topic,
                self.send_payload,
                self.send_button,
                self.quick_on_button,
                self.quick_off_button,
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
