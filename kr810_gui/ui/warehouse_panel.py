"""Card "Kho" (tab MQTT): station and topic of the warehouse commands (processes/warehouse.py)."""

from PySide6.QtWidgets import QDoubleSpinBox, QGridLayout, QHBoxLayout, QLineEdit, QSpinBox

from ..processes.warehouse import MODE_APP, MODE_WAREHOUSE
from ..settings.process import SENSOR_WAIT_SEC
from .theme import button, card, label, segmented, set_state


class WarehousePanel:
    def __init__(self, ros, parent=None, on_saved=None):
        self.ros, self.on_saved = ros, on_saved or (lambda: None)
        self.frame, layout = card("Kho", parent)
        self.mode_buttons, self._group = segmented(((MODE_APP, "App gửi lệnh"), (MODE_WAREHOUSE, "Kho tự gửi lệnh")),
                                                   self.frame)
        row = QHBoxLayout()
        row.setSpacing(0)
        for btn in self.mode_buttons.values():
            btn.clicked.connect(self._mode_changed)
            row.addWidget(btn, 1)
        layout.addLayout(row)
        form = QGridLayout()
        form.setColumnStretch(1, 1)
        self.letter = QLineEdit()
        self.letter.setMaxLength(1)
        self.letter.setFixedWidth(48)
        self.station = QSpinBox()
        self.station.setRange(1, 9)
        self.station.setFixedWidth(64)
        self.topic = QLineEdit()
        self.topic.setPlaceholderText("vd: MASTER")
        self.wait = QDoubleSpinBox()
        self.wait.setRange(*SENSOR_WAIT_SEC)
        self.wait.setDecimals(0)
        self.wait.setSingleStep(30.0)
        self.wait.setSuffix(" giây")
        for line, (text, widget) in enumerate((("Chữ trạm", self.letter), ("Số trạm", self.station),
                                               ("Topic gửi lệnh", self.topic), ("Chờ cảm biến tối đa", self.wait))):
            form.addWidget(label(text, "RowLabel"), line, 0)
            form.addWidget(widget, line, 1)
        layout.addLayout(form)
        self.message = label("", "Banner", wrap=True)
        self.message.hide()
        layout.addWidget(self.message)
        self.save_button = button("Lưu", "primary")
        self.save_button.clicked.connect(self.save)
        layout.addWidget(self.save_button)
        self.fill()
        self.letter.textEdited.connect(self._mark_dirty)
        self.topic.textEdited.connect(self._mark_dirty)
        self.station.valueChanged.connect(self._mark_dirty)
        self.wait.valueChanged.connect(self._mark_dirty)

    def fill(self):
        w = self.ros.processes.warehouse
        self.mode_buttons[w.mode].setChecked(True)
        for widget, value in ((self.station, w.station_number), (self.wait, w.wait_sec)):
            widget.blockSignals(True)
            widget.setValue(value)
            widget.blockSignals(False)
        self.letter.setText(w.station_letter)
        self.topic.setText(w.topic)
        if self.ros.processes.warehouse_error:
            self._show(f"Không dùng được cài đặt kho: {self.ros.processes.warehouse_error}", "bad")

    def values(self):
        mode = next(key for key, btn in self.mode_buttons.items() if btn.isChecked())
        return {"mode": mode, "topic": self.topic.text().strip(), "wait_sec": float(self.wait.value()),
                "station_letter": self.letter.text().strip(), "station_number": int(self.station.value())}

    def save(self):
        ok, reason = self.ros.processes.save_warehouse(self.values())
        if ok:
            self.fill()
            self._show("Đã lưu. Áp dụng từ lần chạy tới.", "ok")
            self.on_saved()
        else:
            self._show(f"Chưa lưu: {reason}", "bad")

    def _mode_changed(self):
        self._mark_dirty()
        if self.mode_buttons[MODE_WAREHOUSE].isChecked():
            self._show("Kho tự gửi lệnh: bấm chạy trước khi kho gửi. Chưa lưu.", "warn")

    def _mark_dirty(self, *_):
        self._show("Có thay đổi chưa lưu.", "warn")

    def _show(self, text, state):
        self.message.setText(text)
        set_state(self.message, state)
        self.message.show()

    def set_locked(self, locked):
        self.frame.setEnabled(not locked)
