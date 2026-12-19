"""Card "Độ cao thả khi Nhập" of the camera tab, mold view (spec 2026-12-16 §5.3).

Teaches the absolute touch and release Z in the mold for an item held with the tray grip:
"Thử Nhập tới trên khuôn" (fixed sequence) -> 1 mm steps -> save touch -> save release. Display and confirmation
only; the application gates every command.
"""

import time

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QGridLayout, QHBoxLayout, QMessageBox

from ..settings.process import (
    HEIGHT_STEP_MM,
    IMPORT_RELEASE_ABOVE_MM,
    IMPORT_TOUCH_WINDOW_MM,
    IMPORT_TRIAL_ABOVE_MM,
    SPEED_PRESETS,
)
from .theme import button, card, label, set_state


class ImportHeightCard:
    def __init__(self, ros, parent=None, speeds=lambda: dict(SPEED_PRESETS[0][1])):
        self.ros = ros
        self._speeds = speeds
        self._heights, self._heights_at, self._confirmed = None, 0.0, False
        self._status, self._idle = {}, False
        self.widget, lay = card("Độ cao thả khi Nhập", parent)
        grid = QGridLayout()
        grid.setColumnStretch(0, 1)
        self.values = {}
        for row, (key, text) in enumerate((("grip_z", "Z kẹp trong khuôn (hiệu chuẩn)"),
                                           ("offset", "Chênh lệch kẹp khay"),
                                           ("predicted", "Dự đoán Z chạm đáy"),
                                           ("touch_z", "Z chạm đáy đã lưu"),
                                           ("release_z", "Z thả đã lưu"),
                                           ("current", "Z hiện tại"))):
            grid.addWidget(label(text, "RowLabel"), row, 0)
            value = label("—", "BigValue" if key == "release_z" else "Value")
            grid.addWidget(value, row, 1, Qt.AlignRight)
            self.values[key] = value
        lay.addLayout(grid)
        self.trial_button = button("Thử Nhập tới trên khuôn", "primary")
        self.trial_button.clicked.connect(self.trial)
        lay.addWidget(self.trial_button)
        row = QHBoxLayout()
        self.step_buttons = []
        for text, delta in ((f"Hạ {HEIGHT_STEP_MM:g} mm", -HEIGHT_STEP_MM), (f"Nâng {HEIGHT_STEP_MM:g} mm", HEIGHT_STEP_MM)):
            b = button(text)
            b.clicked.connect(lambda _=False, d=delta: self.step(d))
            row.addWidget(b, 1)
            self.step_buttons.append(b)
        lay.addLayout(row)
        row = QHBoxLayout()
        self.touch_button = button("Lưu Z chạm đáy", None, "sm",
                                   f"Z hiện tại, trong dự đoán ± {IMPORT_TOUCH_WINDOW_MM:g} mm")
        self.touch_button.clicked.connect(lambda: self._result(self.ros.camera_import_save_touch()))
        self.release_button = button("Lưu Z thả", "primary", "sm",
                                     f"Z hiện tại, từ Z chạm đáy tới + {IMPORT_RELEASE_ABOVE_MM:g} mm")
        self.release_button.clicked.connect(lambda: self._result(self.ros.camera_import_save_release()))
        row.addWidget(self.touch_button, 1)
        row.addWidget(self.release_button, 1)
        lay.addLayout(row)
        self.warn = label("", "Chip", wrap=True)
        set_state(self.warn, "warn")
        lay.addWidget(self.warn)
        self.reason = label("", "Hint", wrap=True)
        lay.addWidget(self.reason)
        self.message = label("", "Hint", wrap=True)
        lay.addWidget(self.message)
        self.widget.hide()

    def _ask(self, title, text):
        return QMessageBox.question(self.widget, title, text, QMessageBox.Yes | QMessageBox.No,
                                    QMessageBox.No) == QMessageBox.Yes

    def _result(self, result, done="Đã lưu."):
        ok, reason = result
        self.message.setText(done if ok else f"Từ chối: {reason}")
        self._heights_at = 0.0
        self.render(self._status, self._idle, True)

    def trial(self):
        processes = self.ros.processes
        plan, reason = processes.import_trial_plan(self._speeds())
        if plan is None:
            return self._result((False, reason))
        slot = next(iter(plan.slots.values()), "?")
        h = self._heights or {}
        stop = (h.get("predicted") or 0.0) + IMPORT_TRIAL_ABOVE_MM
        if self._ask("Thử Nhập tới trên khuôn",
                     f"Lấy vật ở ô {slot}, tới trên khuôn rỗng, hạ tới Z {stop:.1f} rồi DỪNG (vẫn cầm vật). Chạy?"):
            self._result(processes.import_trial(plan), "Đang chạy thử Nhập…")

    def step(self, delta):
        """The first step asks; the next ones (same test) go at once."""
        if not self._confirmed:
            if not self._ask("Hạ/Nâng 1 mm",
                             f"Hạ/nâng {HEIGHT_STEP_MM:g} mm. App không biết vật chạm hay kẹt, nhìn kỹ. Chạy?"):
                return
            self._confirmed = True
        self._result(self.ros.camera_mold_step_height(delta), "")

    def render(self, status, idle, mold):
        self._status, self._idle = status, idle
        self.widget.setVisible(mold)
        if not mold:
            self._confirmed = False
            return
        if time.monotonic() - self._heights_at >= 1.0:
            self._heights_at = time.monotonic()
            self._heights = self.ros.camera_mold_heights()
        h = self._heights or {}

        def mm(key, signed=False):
            v = h.get(key)
            return "—" if v is None else (f"{v:+.1f} mm" if signed else f"{v:.1f} mm")
        self.values["grip_z"].setText(mm("grip_z") if h.get("grip_z") is not None else "chưa hiệu chuẩn")
        self.values["offset"].setText(mm("offset", True) if h.get("offset") is not None else "chưa dạy")
        for key in ("predicted", "touch_z", "release_z"):
            self.values[key].setText(mm(key))
        tcp = status.get("tcp_pos") or []
        self.values["current"].setText(f"{float(tcp[2]):.1f} mm" if len(tcp) >= 3 else "—")
        ready = h.get("predicted") is not None and idle
        self.trial_button.setEnabled(ready)
        for b in self.step_buttons:
            b.setEnabled(ready)
        self.touch_button.setEnabled(ready)
        self.release_button.setEnabled(ready and h.get("touch_z") is not None)
        self.warn.setText(h.get("warn") or "")
        self.warn.setVisible(bool(h.get("warn")))
        self.reason.setText(f"Nhập chưa chạy được: {h['reason']}" if h.get("reason") else "")
        self.reason.setVisible(bool(h.get("reason")))
        go = status.get("go_to") or {}
        if go.get("kind") == "height" and go.get("state") == "failed":
            self.message.setText(f"Không xong: {go.get('reason')}")
        self.message.setVisible(bool(self.message.text()))
