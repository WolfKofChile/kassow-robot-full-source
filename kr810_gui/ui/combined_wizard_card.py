"""Card "Hiệu chỉnh vật + khuôn (một lượt)" of the camera tab (spec 2026-12-16 §5.2).

Display and confirmation only; every step is a backend command that refuses with a reason.
"""

from PySide6.QtWidgets import QGridLayout, QMessageBox, QWidget

from .theme import button, card, label, show_text

STEPS = (
    ("close", "1. Đóng gripper"),
    ("pick", "2. Lưu điểm gắp"),
    ("open", "3. Mở gripper"),
    ("reference", "4. Chụp chuẩn"),
    ("scale", "5. Đo tỉ lệ"),
    ("empty", "6. Chụp khuôn rỗng"),
    ("save", "7. Lưu cả hai"),
    ("cancel", "Huỷ"),
)
TIPS = {
    "close": "Đóng gripper để vật tự định tâm.",
    "pick": "Lưu tư thế hiện tại làm điểm gắp (không chạy).",
    "open": "Mở gripper, vật nằm lại trong khuôn.",
    "reference": "Về tư thế chụp, chụp 15 ảnh (1 vật + 1 khuôn).",
    "scale": "Dịch X/Y ở độ cao chụp, đo tỉ lệ vật và khuôn.",
    "empty": "Lấy vật ra rồi chụp khuôn rỗng (robot đứng yên).",
    "save": "Ghi cả hai hiệu chuẩn (CHƯA KIỂM CHỨNG).",
}


class CombinedWizardCard:
    def __init__(self, ros, parent=None):
        self.ros = ros
        self.widget, lay = card("Hiệu chỉnh vật + khuôn (một lượt)", parent)
        self.start_button = button("Bắt đầu hiệu chỉnh một lượt", "ghost", "sm")
        self.start_button.clicked.connect(lambda: self._result(self.ros.camera_combined_start()))
        lay.addWidget(self.start_button)
        self.steps = QWidget()
        grid = QGridLayout(self.steps)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setSpacing(6)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)
        self.buttons = {}
        for i, (key, text) in enumerate(STEPS):
            b = button(text, "primary" if key == "save" else "ghost", "sm", TIPS.get(key))
            b.setMinimumWidth(150)
            b.setEnabled(False)
            b.clicked.connect(lambda _=False, k=key: self.action(k))
            grid.addWidget(b, i // 2, i % 2)
            self.buttons[key] = b
        lay.addWidget(self.steps)
        self.message = label("", "Hint", wrap=True)
        lay.addWidget(self.message)
        self.summary = label("", "RowLabel", wrap=True)
        lay.addWidget(self.summary)
        self.message.hide()
        self.summary.hide()
        self.steps.hide()

    def _ask(self, title, text):
        return QMessageBox.question(self.widget, title, text, QMessageBox.Yes | QMessageBox.No,
                                    QMessageBox.No) == QMessageBox.Yes

    def _result(self, result):
        if isinstance(result, tuple):
            ok, reason = result
        else:
            ok, reason = bool(result), "xem Nhật ký"
        if not ok:
            show_text(self.message, f"Từ chối: {reason}")

    def action(self, key):
        ros = self.ros
        if key == "close":
            if self._ask("Đóng gripper", "Vật trong khuôn, ngón bao quanh vật? Đóng gripper?"):
                self._result(ros.gripper_close())
        elif key == "pick":
            self._result(ros.camera_combined_set_pick_pose())
        elif key == "open":
            if self._ask("Mở gripper", "Mở gripper, vật nằm lại trong khuôn?"):
                self._result(ros.gripper_open())
        elif key == "reference":
            if self._ask("Về tư thế chụp + chụp chuẩn",
                         "Nhấc thẳng lên, về tư thế chụp, chụp 15 ảnh. Gripper đã mở? Chạy?"):
                self._result(ros.camera_combined_capture_reference())
        elif key == "scale":
            plan = ros.camera_combined_scale_plan()
            if not plan.get("moves"):
                show_text(self.message, f"Từ chối: {plan.get('reason')}")
                return
            moves = ", ".join(f"{dx:+g} X / {dy:+g} Y" for dx, dy in plan["moves"])
            if self._ask("Đo tỉ lệ (vật + khuôn)",
                         f"Dịch {moves} mm ở độ cao chụp (~{plan['duration_s']:.0f} s). Chạy?"):
                self._result(ros.camera_combined_measure_scale())
        elif key == "empty":
            if self._ask("Chụp khuôn rỗng", "Đã lấy vật ra, khuôn không xê dịch? Chụp?"):
                self._result(ros.camera_combined_capture_empty_mold())
        elif key == "save":
            if self._ask("Lưu hiệu chuẩn vật + khuôn",
                         "Ghi đè hiệu chuẩn vật và khuôn (có sao lưu)?"):
                self._result(ros.camera_combined_save())
        elif key == "cancel":
            self._result(ros.camera_combined_cancel())

    def render(self, status, idle):
        w = status.get("camera_combined_wizard") or {}
        active, busy = bool(w.get("active")), bool(w.get("busy"))
        d = w.get("draft") or {}
        free = active and not busy
        robot = free and idle
        holding = bool((status.get("cell") or {}).get("holding"))
        gripper_free = robot and not status.get("gripper_busy")
        limits = w.get("suggested_limits") or {}
        ready = {
            "close": gripper_free and not d.get("pick"),
            "pick": free,
            "open": gripper_free and bool(d.get("pick")),
            "reference": robot and bool(d.get("pick")) and not holding,
            "scale": robot and bool(d.get("reference")),
            "empty": robot and bool(d.get("at_capture")) and bool((d.get("scale") or {}).get("measured")),
            "save": free and bool(d.get("mold_reference")) and bool(limits.get("disc")) and bool(limits.get("mold")),
            "cancel": free,
        }
        for key, b in self.buttons.items():
            b.setEnabled(ready[key])
        self.start_button.setVisible(not active)
        self.start_button.setEnabled(idle and not active)
        self.steps.setVisible(active)
        show_text(self.message, w.get("message", "") if active or w.get("message") else "")
        if not active:
            show_text(self.summary, "")
            return
        lines = []
        if d.get("pick"):
            lines.append(f"Điểm gắp: {[round(v, 2) for v in d['pick']['tcp']]}")
        if d.get("reference"):
            lines.append(f"Vật (pixel chuẩn): {d['reference']['pixel']} · khuôn có vật: {d['mold_occupied']['pixel']}")
        for key, name in (("scale", "vật"), ("mold_scale", "khuôn")):
            s = d.get(key) or {}
            if s.get("measured"):
                lines.append(f"Tỉ lệ {name}: {s.get('scales_mm_per_px')} mm/px, sai số {s.get('residual_px')} px")
        if d.get("mold_reference"):
            lines.append(f"Khuôn rỗng: {d['mold_reference']['pixel']}")
        if w.get("limits_state"):
            lines.append(f"Giới hạn gợi ý: {w['limits_state']}")
        show_text(self.summary, "\n".join(lines))
