"""Tab "Camera gắp": camera-centred pick (phase 1) and the workspace calibration wizard.

Presentation only. Every gate lives in RobotApplication (camera_pick_available,
camera_pick_to_grip, camera_pick_wizard_*); this widget greys buttons out,
asks for confirmation before every robot motion or file write and shows the
steps, the last measurement and a live preview with the robot BASE X/Y axes as
thin lines through the camera centre, the disc projected onto both axes and the
gripper offset from the camera centre.
"""

import math
import os
import time

from PySide6.QtCore import QPointF, QTimer
from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPen
from PySide6.QtWidgets import (
    QCheckBox, QDoubleSpinBox, QFrame, QGridLayout, QHBoxLayout, QMessageBox, QVBoxLayout, QWidget,
)

from ..settings.camera_pick import (
    SPEED_LIMITS,
)
from .calibration_check_panel import CalibrationCheckPanel
from .combined_wizard_card import CombinedWizardCard
from .import_height_card import ImportHeightCard
from .speed_row import preset_row, speed_row
from .theme import ACCENT, BORDER_STRONG, DANGER, SUCCESS, button, card, chip, label, segmented, set_state

PREVIEW_SMOOTH_SAMPLES = 3       # same smoothing as the webserver camera app (robot_pick.py)
PREVIEW_SMOOTH_RESET_PX = 3.0
PREVIEW_PICK_MAX_AGE_S = 1.0     # e.g. while a measurement pauses preview detection

SPEED_ROWS = (
    ("joint_deg_s", "Về tư thế chụp", "°/s"),
    ("linear_mm_s", "Dịch + tiếp cận", "mm/s"),
    ("descent_mm_s", "Hạ xuống", "mm/s"),
)

STEPS = (
    ("CAM_1", "Về tư thế chụp"),
    ("CAM_2", "Chụp + nhận dạng"),
    ("CAM_3", "Kiểm tra giới hạn"),
    ("CAM_4", "Căn tâm camera"),
    ("CAM_5", "Tiếp cận"),
    ("CAM_6", "Hạ xuống"),
)
BUSY_STATES = {"starting", "running"}
RUN_TEXT = "Tới vị trí gắp (camera)"
WIZARD_BUTTONS = (
    ("capture", "1. Tư thế chụp"),
    ("pick", "2. Lưu điểm gắp"),
    ("reference", "3. Chụp chuẩn"),
    ("scale", "4. Đo tỉ lệ"),
    ("save", "5. Lưu hiệu chuẩn"),
)
# The empty mold: grip the item at its bottom, go to the capture pose, take the item out, photograph.
MOLD_RUN_TEXT = "Thử khuôn"
MOLD_WIZARD_BUTTONS = (
    ("pick", "1. Lưu điểm khuôn"),
    ("to_capture", "2. Về tư thế chụp"),
    ("reference", "3. Chụp khuôn rỗng"),
    ("scale", "4. Đo tỉ lệ"),
    ("save", "5. Lưu hiệu chuẩn"),
)
MOLD_TIPS = {
    "pick": "Đang kẹp vật nằm sát đáy khuôn.",
    "to_capture": "Mở gripper trước. Robot nâng thẳng lên rồi về tư thế chụp.",
    "reference": "Lấy vật ra, không xê dịch khuôn, rồi bấm. Robot đứng yên.",
    "scale": "Robot dịch tới ±40 mm quanh tư thế chụp, khuôn vẫn rỗng.",
}
WIZARD_TIPS = {
    "capture": "Tuỳ chọn: lấy vị trí robot hiện tại làm tư thế chụp mới.",
    "pick": "Gripper đồng tâm với đĩa, ở độ cao gắp.",
    "reference": "Robot nâng lên, về tư thế chụp và chụp. Không chạm vào đĩa.",
    "scale": "Robot dịch tới ±40 mm quanh tư thế chụp.",
}
WIZARD_CONFIRM = {
    "reference": ("Chụp chuẩn", "Nhấc lên, về tư thế chụp, chụp 15 khung. Đĩa nằm yên. Chạy?"),
    "to_capture": ("Về tư thế chụp", "Gripper đã mở? Nhấc lên khỏi khuôn, về tư thế chụp. Chạy?"),
    "scale": ("Đo tỉ lệ", "Dịch {moves} ở độ cao chụp (~{duration:.0f} s). Chạy?"),
    "save": ("Lưu hiệu chuẩn", "Ghi hiệu chuẩn mới (có sao lưu, CHƯA KIỂM CHỨNG)?"),
}


WORKER_TEXT = {"ready": "Camera sẵn sàng", "not started": "Camera chưa chạy", "starting": "Camera đang mở",
               "error": "Camera lỗi"}


class CameraPickPanel:
    def __init__(self, ros, parent=None, on_frame=None):
        self.ros = ros
        self.on_frame = on_frame or (lambda _image: None)
        self._status, self._idle = {}, False
        self._preview_stamp = None
        self._disc_hist = []          # display only: recent preview detections of a disc that stays put
        self._mold_hist = []          # same for the mold
        self.widget = QWidget(parent)
        root = QVBoxLayout(self.widget)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(10)

        self.target = "disc"
        self.target_buttons, self._target_group = segmented((("disc", "Vật"), ("mold", "Khuôn")), self.widget)
        row = QHBoxLayout()
        row.setSpacing(0)
        for key, btn in self.target_buttons.items():
            btn.clicked.connect(lambda _=False, k=key: self.set_target(k))
            row.addWidget(btn, 1)
        self.target_buttons["disc"].setChecked(True)
        root.addLayout(row)

        main, lay = card("Gắp theo camera")
        head = QHBoxLayout()
        self.status_label = chip("Camera: —", "idle")
        head.addWidget(self.status_label)
        head.addStretch(1)
        self.restart_button = button("Khởi động lại", "ghost", "sm")
        self.restart_button.clicked.connect(lambda: self.ros.start_camera_pick_worker())
        head.addWidget(self.restart_button)
        lay.addLayout(head)
        self.run_button = button(RUN_TEXT, "primary", "lg")
        self.run_button.setEnabled(False)
        self.run_button.clicked.connect(self.confirm_and_run)
        lay.addWidget(self.run_button)
        self.capture_button = button("Về tư thế chụp")
        self.capture_button.setEnabled(False)
        self.capture_button.clicked.connect(self.confirm_to_capture)
        lay.addWidget(self.capture_button)
        self.reason_label = label("", "Hint", wrap=True)
        lay.addWidget(self.reason_label)
        self.verify_button = button("Gripper đồng tâm — xác nhận", "primary", "sm")
        self.verify_button.setEnabled(False)
        self.verify_button.setVisible(False)
        self.verify_button.clicked.connect(self.confirm_verified)
        lay.addWidget(self.verify_button)
        self.preview_box = QCheckBox("Xem trực tiếp")
        self.preview_box.toggled.connect(self._toggle_preview)
        lay.addWidget(self.preview_box)

        # Progress: one bar of six segments and the current step only.
        self.step_bar = []
        self.progress_box = QWidget()
        progress = QVBoxLayout(self.progress_box)
        progress.setContentsMargins(0, 2, 0, 0)
        progress.setSpacing(6)
        bar = QHBoxLayout()
        bar.setSpacing(4)
        for _key, text in STEPS:
            seg = QFrame()
            seg.setFixedHeight(5)
            seg.setToolTip(text)
            bar.addWidget(seg, 1)
            self.step_bar.append(seg)
        progress.addLayout(bar)
        self.step_text = label("", "RowLabel", wrap=True)
        progress.addWidget(self.step_text)
        self.result_label = label("", "Value", wrap=True)
        progress.addWidget(self.result_label)
        lay.addWidget(self.progress_box)
        root.addWidget(main)

        speed_card, speed_lay = card("Tốc độ")
        grid = QGridLayout()
        grid.setHorizontalSpacing(8)
        saved = self.ros.camera_pick_speeds()
        self.speed_boxes = {}
        for row, (key, text, unit) in enumerate(SPEED_ROWS):
            lo, hi, _ = SPEED_LIMITS[key]
            box = QDoubleSpinBox()
            box.setRange(lo, hi)
            box.setDecimals(1)
            box.setSingleStep(1.0 if key == "joint_deg_s" else 5.0)
            box.setSuffix(f" {unit}")
            box.setKeyboardTracking(False)  # typing applies on Enter / focus-out
            box.setValue(saved[key])
            box.valueChanged.connect(self._speeds_changed)
            grid.addWidget(speed_row(text, box, 1.0 if key == "joint_deg_s" else 5.0), row, 0)
            self.speed_boxes[key] = box
        grid.setColumnStretch(0, 1)
        self.speed_presets = preset_row(self.widget, list(self.speed_boxes.values()), (
            ("Chậm", (10.0, 20.0, 10.0)), ("Vừa", (20.0, 40.0, 20.0)), ("Nhanh", (30.0, 80.0, 40.0))))
        speed_lay.addLayout(self.speed_presets)
        speed_lay.addLayout(grid)
        root.addWidget(speed_card)

        self.combined_card = CombinedWizardCard(ros, self.widget)
        root.addWidget(self.combined_card.widget)

        wiz, outer = card("Hiệu chỉnh riêng")
        self.separate_toggle = button("Hiện", "ghost", "sm",
                                      "Hiệu chỉnh vật hoặc khuôn riêng (đặt tư thế chụp mới phải làm ở đây, phần Vật)")
        self.separate_toggle.clicked.connect(lambda: self._show_separate(not self.separate_body.isVisible()))
        outer.addWidget(self.separate_toggle)
        self.separate_body = QWidget()
        wiz_lay = QVBoxLayout(self.separate_body)
        wiz_lay.setContentsMargins(0, 0, 0, 0)
        wiz_lay.setSpacing(8)
        outer.addWidget(self.separate_body)
        self.separate_body.hide()
        self.wizard_start_button = button("Bắt đầu hiệu chỉnh", "ghost", "sm")
        self.wizard_start_button.clicked.connect(lambda: self._show_result(self.ros.camera_pick_wizard_start(**self._for())))
        wiz_lay.addWidget(self.wizard_start_button)
        self.wizard_buttons = {}
        self.wizard_steps = QWidget()
        wgrid = QGridLayout(self.wizard_steps)
        wgrid.setContentsMargins(0, 0, 0, 0)
        wgrid.setSpacing(6)
        wgrid.setColumnStretch(0, 1)
        wgrid.setColumnStretch(1, 1)
        wiz_lay.addWidget(self.wizard_steps)
        self.wizard_grid = wgrid
        self._build_wizard_buttons()
        self.wizard_cancel_button = button("Huỷ", "ghost", "sm")
        self.wizard_cancel_button.setEnabled(False)
        self.wizard_cancel_button.clicked.connect(lambda: self._show_result(self.ros.camera_pick_wizard_cancel(**self._for())))
        wgrid.addWidget(self.wizard_cancel_button, 2, 1)      # below the five steps
        self.wizard_label = label("", "Hint", wrap=True)
        wiz_lay.addWidget(self.wizard_label)
        self.review_label = label("", "RowLabel", wrap=True)
        wiz_lay.addWidget(self.review_label)
        root.addWidget(wiz)
        self.height_card = ImportHeightCard(ros, self.widget, speeds=self.current_speeds)
        root.addWidget(self.height_card.widget)
        self.check_panel = CalibrationCheckPanel(ros, self.widget, target=lambda: self.target,
                                                 speed=lambda: self.current_speeds()["joint_deg_s"])
        root.addWidget(self.check_panel.widget)
        root.addStretch(1)
        self._shown_measurement = None

        self._timer = QTimer(self.widget)
        self._timer.setInterval(30)   # a new preview frame is shown within 30 ms (worker: 15 fps)
        self._timer.timeout.connect(self.preview_tick)

    def _show_separate(self, show):
        self.separate_body.setVisible(show)
        self.separate_toggle.setText("Ẩn" if show else "Hiện")

    # ------------------------------------------------------------------ disc / mold
    def _for(self):
        """Arguments of a backend call for the calibration shown (the disc is the default)."""
        return {} if self.target == "disc" else {"target": self.target}

    def run_text(self):
        return RUN_TEXT if self.target == "disc" else MOLD_RUN_TEXT

    def set_target(self, target):
        self.target = target
        self.target_buttons[target].setChecked(True)
        self._build_wizard_buttons()
        self.height_card._heights_at = 0.0
        self.render(self._status)

    def _build_wizard_buttons(self):
        for b in self.wizard_buttons.values():
            self.wizard_grid.removeWidget(b)
            b.hide()
            b.deleteLater()
        self.wizard_buttons = {}
        mold = self.target == "mold"
        for i, (key, text) in enumerate(MOLD_WIZARD_BUTTONS if mold else WIZARD_BUTTONS):
            b = button(text, "ghost", "sm", (MOLD_TIPS if mold else WIZARD_TIPS).get(key))
            b.setMinimumWidth(150)
            b.setEnabled(False)
            b.clicked.connect(lambda _=False, k=key: self.wizard_action(k))
            self.wizard_grid.addWidget(b, i // 2, i % 2)
            self.wizard_buttons[key] = b

    # ------------------------------------------------------------------ status
    def render(self, status):
        self._status = status = status or {}
        available, reason = self.ros.camera_pick_available()
        state = status.get("camera_pick_state", "idle")
        idle = (bool(status.get("app_enabled")) and not status.get("motion_busy")
                and status.get("command_owner") is None and state not in BUSY_STATES)
        self._idle = idle
        mold = self.target == "mold"
        shown = status.get("camera_pick_target", "disc") == self.target     # the last run was with this calibration
        calibrated = not mold or status.get("camera_mold_verified") is not None
        self.run_button.setEnabled(bool(available) and idle and calibrated)
        self.capture_button.setEnabled(idle)   # the app refuses (in the log) when there is no capture pose
        for box in self.speed_boxes.values():
            box.setEnabled(state not in BUSY_STATES)   # a running cycle keeps the speeds it started with
        unverified = status.get("camera_mold_verified" if mold else "camera_pick_verified") is False
        self.run_button.setText(self.run_text() + (" — CHƯA KIỂM CHỨNG" if unverified else ""))
        self.verify_button.setVisible(unverified)
        self.verify_button.setEnabled(unverified and state == "done" and shown)
        if not available and str(reason) in ("vision worker not started", "vision worker starting"):
            self.reason_label.setText("")          # the camera chip already says it; an error keeps its detail
        elif not available:
            self.reason_label.setText(f"Chưa dùng được: {reason}")
        elif not status.get("app_enabled"):
            self.reason_label.setText("Bật ĐIỀU KHIỂN (APP ENABLE) để chạy.")
        elif not calibrated:
            self.reason_label.setText("Chưa hiệu chuẩn khuôn.")
        else:
            self.reason_label.setText("")
        info = self.ros.camera_pick_worker_info()
        worker = str(info.get("state", "?"))
        self.status_label.setText(WORKER_TEXT.get(worker, f"Camera: {worker}"))
        self.status_label.setToolTip(str(info.get("detail") or ""))
        set_state(self.status_label, {"ready": "ok", "error": "bad"}.get(worker, "idle"))
        self.reason_label.setVisible(bool(self.reason_label.text()))
        shown_state = state if shown else "idle"
        self._render_steps(shown_state, status.get("camera_pick_step", "") if shown else "")
        self._render_result(shown_state, status if shown else {})
        wizard = status.get("camera_mold_wizard" if mold else "camera_pick_wizard") or {}
        if wizard.get("active") and not self.separate_body.isVisible():
            self._show_separate(True)                  # an open separate wizard is never hidden
        self._render_wizard(wizard, idle)
        self.combined_card.render(status, idle)
        for key, b in self.target_buttons.items():   # an open wizard stays in view
            b.setEnabled(key == self.target or not wizard.get("active"))
        self.height_card.render(status, idle, mold)
        self._show_measurement(status.get("camera_pick_last") or {},
                               mold=status.get("camera_pick_target") == "mold")
        self.check_panel.render(status)

    def _render_wizard(self, w, idle):
        active, busy = bool(w.get("active")), bool(w.get("busy"))
        draft = w.get("draft") or {}
        free = active and not busy
        robot_ok = free and idle
        self.wizard_start_button.setEnabled(not active and idle)
        self.wizard_start_button.setVisible(not active)
        self.wizard_steps.setVisible(active)
        self.wizard_cancel_button.setEnabled(free)
        ready = {
            "capture": free,
            "to_capture": robot_ok and bool(draft.get("pick")),
            "pick": free and bool(draft.get("capture")),
            "reference": robot_ok and bool(draft.get("pick")) and (self.target == "disc" or bool(draft.get("at_capture"))),
            "scale": robot_ok and bool(draft.get("reference")),
            "save": free and bool(draft.get("reference")) and bool(draft.get("scale")) and not w.get("needs_scale")
                    and bool(w.get("suggested_limits")),
        }
        for key, b in self.wizard_buttons.items():
            b.setEnabled(ready[key])
        text = w.get("message", "") if active else ""
        if active and w.get("needs_scale"):
            text += ("\n" if text else "") + "BẮT BUỘC đo tỉ lệ trước khi lưu."
        if active and w.get("limits_state") == "computing":
            text += ("\n" if text else "") + "Đang tính giới hạn gợi ý theo tầm với…"
        self.wizard_label.setText(text)
        self.review_label.setText(self._review_text(w) if active else "")
        for lab in (self.wizard_label, self.review_label):
            lab.setVisible(bool(lab.text()))

    @staticmethod
    def _review_text(w):
        comp = w.get("comparison") or {}
        old, new = comp.get("current") or {}, comp.get("new") or {}

        def fmt(v):
            if v is None:
                return "—"
            if isinstance(v, dict):
                return f"X {v['x'][0]:g}…{v['x'][1]:+g}<br>Y {v['y'][0]:g}…{v['y'][1]:+g}"
            if v and isinstance(v[0], list):
                return f"{1.0 / math.hypot(v[0][0], v[1][0]):.3f} / {1.0 / math.hypot(v[0][1], v[1][1]):.3f}"
            return ", ".join(f"{x:.1f}" for x in v)
        rows = (("Pixel", "reference_pixel"), ("Điểm gắp", "pick_tcp"), ("Chụp", "capture_tcp"),
                ("Tỉ lệ mm/px", "px_per_mm"), ("Giới hạn", "limits"))
        cells = "".join(
            f"<tr><td style='color:#8a94a3'>{name}&nbsp;&nbsp;</td><td>{fmt(old.get(key))}&nbsp;&nbsp;</td>"
            f"<td>{fmt(new.get(key))}</td></tr>" for name, key in rows)
        head = "<tr style='color:#8a94a3'><td></td><td>Cũ</td><td>Mới</td></tr>"
        return f"<table cellspacing='0' cellpadding='1'>{head}{cells}</table>"

    def _show_result(self, result):
        ok, reason = result if isinstance(result, tuple) else (bool(result), "")
        if not ok and reason:
            self.wizard_label.setText(f"Từ chối: {reason}")
            self.wizard_label.show()

    def _show_measurement(self, last, mold=False):
        """After a run, show the last measured photo with the disc (unless the live preview is on)."""
        image_path, pixel = last.get("image"), last.get("pixel")
        if not image_path or pixel is None or self.preview_box.isChecked():
            return
        key = (image_path, tuple(pixel))
        if key == self._shown_measurement:
            return
        self._shown_measurement = key
        image = QImage(image_path)
        if image.isNull():
            return
        overlay = self.ros.camera_pick_overlay(pixel)
        if overlay is not None and last.get("pick_tcp"):
            overlay["pick_tcp"] = last["pick_tcp"]
        if overlay is not None and mold:    # the overlay's mm use the disc height; the mold mouth is lower
            overlay["disc_from_camera_mm"] = None
        draw_overlay(image, overlay)
        self.on_frame(image)

    def _render_steps(self, state, step):
        current = next((i for i, (key, _) in enumerate(STEPS) if step.startswith(key)), None)
        failed = state in ("error", "aborted")
        for i, seg in enumerate(self.step_bar):
            color = BORDER_STRONG
            if state == "done" or (current is not None and state != "idle" and i < current):
                color = SUCCESS
            elif current is not None and state != "idle" and i == current:
                color = DANGER if failed else ACCENT
            seg.setStyleSheet(f"background: {color}; border: none; border-radius: 2px;")
        if current is not None and state in ("running", "starting"):
            self.step_text.setText(f"{current + 1}/{len(STEPS)}  {STEPS[current][1]}")
        elif current is not None and failed:
            self.step_text.setText(f"DỪNG ở {current + 1}/{len(STEPS)}  {STEPS[current][1]}")
        else:
            self.step_text.setText("ĐÃ TỚI · gripper chưa đóng" if state == "done" else "")
        self.step_text.setVisible(bool(self.step_text.text()))
        self.step_text.setStyleSheet(f"color: {SUCCESS if state == 'done' else DANGER if failed else '#e7eaf0'}; font-weight: 700;")
        self.progress_box.setVisible(state != "idle")

    def _render_result(self, state, status):
        lines = []
        last = status.get("camera_pick_last") or {}
        if state in ("error", "aborted"):
            lines.append(str(status.get("camera_pick_reason", "")))
        if last.get("offset_mm"):
            dx, dy = last["offset_mm"]
            lines.append(f"Lệch  X {dx:+.1f}  Y {dy:+.1f}  (còn {last.get('residual_mm', 0.0):.2f} mm)")
        if last.get("pick_tcp"):
            x, y, z = last["pick_tcp"]
            lines.append(f"Gắp   X {x:.1f}  Y {y:.1f}  Z {z:.0f}")
        self.result_label.setText("\n".join(lines))

    # ------------------------------------------------------------------ command
    def current_speeds(self):
        return {key: round(float(box.value()), 1) for key, box in self.speed_boxes.items()}

    def _speeds_changed(self, _value=None):
        ok, _reason = self.ros.camera_pick_set_speeds(self.current_speeds())
        if not ok:   # refused (should not happen inside the box ranges): show what the app really uses
            saved = self.ros.camera_pick_speeds()
            for key, box in self.speed_boxes.items():
                box.blockSignals(True)
                box.setValue(saved[key])
                box.blockSignals(False)

    def confirm_and_run(self):
        speeds = self.current_speeds()   # exactly these values run (the app checks them again)
        text = (
            f"Về tư thế chụp ({speeds['joint_deg_s']:g}°/s) → đo ({speeds['linear_mm_s']:g} mm/s) → hạ xuống "
            f"điểm gắp ({speeds['descent_mm_s']:g} mm/s) và DỪNG (gripper không đóng).\n"
            + ("Khuôn phải RỖNG, gripper không cầm vật.\n" if self.target == "mold" else "") +
            "Chạy?"
        )
        if self.run_button.text() != self.run_text():
            text = "Lần KIỂM CHỨNG: nhìn gripper khi hạ xuống.\n" + text
        answer = QMessageBox.question(self.widget, self.run_text(), text, QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if answer == QMessageBox.Yes:
            self.ros.camera_pick_to_grip(speeds, **self._for())

    def confirm_to_capture(self):
        speed = self.current_speeds()["joint_deg_s"]
        text = (f"MoveJoint tới tư thế chụp ({speed:g}°/s).\n"
                "Tay đang sát vật/khuôn/khay thì nâng lên trước. Đi?")
        if QMessageBox.question(self.widget, "Về tư thế chụp", text, QMessageBox.Yes | QMessageBox.No,
                                QMessageBox.No) == QMessageBox.Yes:
            if not self.ros.camera_pick_to_capture(speed, **self._for()):
                self.reason_label.setText("Không đi được: xem dòng CAPTURE POSE trong Nhật ký.")

    def confirm_verified(self):
        answer = QMessageBox.question(
            self.widget, "Xác nhận kiểm chứng",
            f"Gripper đồng tâm với {'đĩa' if self.target == 'disc' else 'khuôn'}? Đánh dấu ĐÃ KIỂM CHỨNG?",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if answer == QMessageBox.Yes:
            ok, reason = self.ros.camera_pick_confirm_verified(**self._for())
            if not ok:
                self.reason_label.setText(f"Không xác nhận được: {reason}")

    def wizard_action(self, key):
        if key in WIZARD_CONFIRM and not (key == "reference" and self.target == "mold"):   # no motion there
            title, text = WIZARD_CONFIRM[key]
            if key == "scale":   # the move lengths depend on reach and view: show the plan the robot will run
                plan = self.ros.camera_pick_wizard_scale_plan(**self._for())
                if not plan.get("moves"):
                    self.wizard_label.setText(f"Từ chối: {plan.get('reason', '')}")
                    return
                moves = ", ".join(f"{dx:+g} X" if dx else f"{dy:+g} Y" for dx, dy in plan["moves"])
                text = text.format(moves=moves + " mm", duration=plan["duration_s"])
            if QMessageBox.question(self.widget, title, text, QMessageBox.Yes | QMessageBox.No,
                                    QMessageBox.No) != QMessageBox.Yes:
                return
        if key == "to_capture":     # mold only
            return self._show_result(self.ros.camera_pick_wizard_to_capture())
        call = {"capture": self.ros.camera_pick_wizard_set_capture_pose,
                "pick": self.ros.camera_pick_wizard_set_pick_pose,
                "reference": self.ros.camera_pick_wizard_capture_reference,
                "scale": self.ros.camera_pick_wizard_measure_scale,
                "save": self.ros.camera_pick_wizard_save}[key]
        self._show_result(call(**self._for()))

    # ------------------------------------------------------------------ preview
    def _toggle_preview(self, on):
        self.ros.camera_pick_set_preview(on)
        (self._timer.start if on else self._timer.stop)()

    def preview_tick(self):
        path = self.ros.camera_pick_preview_path()
        if not path:
            return
        try:
            stamp = (path, os.path.getmtime(path))
        except OSError:
            return
        if stamp == self._preview_stamp:
            return
        self._preview_stamp = stamp
        image = QImage(path)
        if image.isNull():
            return
        disc = self._smoothed_disc(getattr(self.ros, "camera_pick_preview_pick", lambda: None)())
        overlay = self.ros.camera_pick_overlay(disc, live=True) if disc else self.ros.camera_pick_overlay()
        draw_overlay(image, overlay)
        place = getattr(self.ros, "camera_pick_preview_place", lambda: None)()
        mold = self._smoothed_mold(place)
        if mold is not None:
            draw_mold(image, self.ros.camera_pick_mold_overlay(mold, disc), float(place.get("cup_radius_px") or 0.0))
        self.on_frame(image)

    def _smoothed_disc(self, pick, now=None):
        """Display only: median of the last PREVIEW_SMOOTH_SAMPLES detections while the disc stays within
        PREVIEW_SMOOTH_RESET_PX; a detection older than PREVIEW_PICK_MAX_AGE_S counts as none."""
        return self._smoothed(pick, "_disc_hist", now)

    def _smoothed_mold(self, place, now=None):
        return self._smoothed(place, "_mold_hist", now)

    def _smoothed(self, pick, attr, now=None):
        now = time.time() if now is None else now
        if not pick or now - float(pick.get("captured_at", now)) > PREVIEW_PICK_MAX_AGE_S:
            setattr(self, attr, [])
            return None
        p = (float(pick["x"]), float(pick["y"]))
        h = getattr(self, attr)
        if h and math.hypot(p[0] - h[-1][0], p[1] - h[-1][1]) > PREVIEW_SMOOTH_RESET_PX:
            h = []
        if not h or p != h[-1]:            # the same detection rides on several frames: count it once
            h = (h + [p])[-PREVIEW_SMOOTH_SAMPLES:]
        setattr(self, attr, h)
        xs, ys = sorted(v[0] for v in h), sorted(v[1] for v in h)
        mid = len(h) // 2
        if len(h) % 2:
            return (xs[mid], ys[mid])
        return ((xs[mid - 1] + xs[mid]) / 2.0, (ys[mid - 1] + ys[mid]) / 2.0)


def _label(p, at, text, color, *, anchor="left"):
    """Text on a dark box; ``anchor`` right puts the box left of ``at``."""
    fm = p.fontMetrics()
    w, h = fm.horizontalAdvance(text) + 10, fm.height() + 4
    x = at.x() - w if anchor == "right" else at.x()
    p.fillRect(int(x), int(at.y() - h + 4), w, h, QColor(0, 0, 0, 170))
    p.setPen(QPen(color, 1))
    p.drawText(QPointF(x + 5, at.y()), text)


def _info_box(p, at, lines):
    """Lines of (text, colour) on one dark box with its top-left corner at ``at``."""
    fm = p.fontMetrics()
    h = fm.height() + 4
    w = max(fm.horizontalAdvance(t) for t, _ in lines) + 14
    p.fillRect(int(at.x()), int(at.y()), w, h * len(lines) + 6, QColor(0, 0, 0, 175))
    for i, (text, color) in enumerate(lines):
        p.setPen(QPen(color, 1))
        p.drawText(QPointF(at.x() + 7, at.y() + h * (i + 1) - 2), text)


def _dashed(p, a, b, dash=7.0, gap=5.0):
    """Dashed line a -> b drawn as short segments (cheap and identical on every Qt style)."""
    d = b - a
    length = math.hypot(d.x(), d.y())
    if length < 1.0:
        return
    u = d / length
    t = 0.0
    while t < length:
        p.drawLine(a + u * t, a + u * min(t + dash, length))
        t += dash + gap


def draw_mold(image, mold, radius_px=0.0):
    """Display only: the live mold (cyan) with its pixel and, when they hold, mm from the camera centre."""
    if not mold:
        return image
    cyan = QColor(0, 220, 255)
    x, y = mold["mold"]
    p = QPainter(image)
    p.setRenderHint(QPainter.Antialiasing)
    font = QFont(p.font())
    font.setPointSize(13)
    font.setBold(True)
    p.setFont(font)
    h = p.fontMetrics().height() + 4
    c = QPointF(x, y)
    p.setPen(QPen(cyan, 2))
    if radius_px > 0:
        p.drawEllipse(c, radius_px, radius_px)
    p.drawLine(QPointF(x - 10, y), QPointF(x + 10, y))
    p.drawLine(QPointF(x, y - 10), QPointF(x, y + 10))
    r = radius_px * 0.72 if radius_px > 0 else 8.0
    _label(p, QPointF(x + r + 6, y - r), f"KHUÔN ({x:.0f}, {y:.0f}) px", cyan)
    rel = mold.get("mold_from_camera_mm")
    if rel is not None:
        lines = [(f"Khuôn so với tâm camera: X {rel[0]:+.1f}  Y {rel[1]:+.1f} mm · pixel ({x:.1f}, {y:.1f})", cyan)]
    else:
        lines = [(f"Khuôn: pixel ({x:.1f}, {y:.1f})", cyan)]
        if mold.get("mold_note"):
            lines.append((mold["mold_note"], QColor(255, 150, 0)))
    if mold.get("disc_gap_mm") is not None:
        lines.append((f"Vật lệch tâm khuôn: {mold['disc_gap_mm']:.1f} mm", QColor(255, 150, 0)))
    _info_box(p, QPointF(8, 10 + 0 * h), lines)
    p.end()
    return image


def draw_overlay(image, overlay):
    """Robot BASE X/Y axes as thin full-screen lines through the camera centre, the disc projected
    onto both axes (X / Y in mm from the camera centre at the feet) and an info box."""
    p = QPainter(image)
    p.setRenderHint(QPainter.Antialiasing)
    font = QFont(p.font())
    font.setPointSize(13)
    font.setBold(True)
    p.setFont(font)
    h = p.fontMetrics().height() + 4
    yellow, white, magenta = QColor(255, 230, 0), QColor(255, 255, 255), QColor(255, 60, 255)
    red, green = QColor(255, 70, 70), QColor(70, 230, 70)
    c = QPointF(*(overlay or {}).get("camera_centre", (image.width() / 2.0, image.height() / 2.0)))
    disc = (overlay or {}).get("disc")
    rel = (overlay or {}).get("disc_from_camera_mm")
    d = QPointF(*disc) if disc is not None and rel is not None else None
    bare = QPointF(*disc) if disc is not None and rel is None else None   # disc seen, mm not valid here
    sx = 1.0 if d is not None and d.x() >= c.x() else -1.0      # disc right (+1) / left of the centre
    sy = 1.0 if d is None or d.y() >= c.y() else -1.0           # disc below (+1) / above the centre
    if overlay:
        for key, vec, name, color in (("x_axis", overlay["x_dir"], "+X", red),
                                      ("y_axis", overlay["y_dir"], "+Y", green)):
            neg, pos = (QPointF(*e) for e in overlay[key])
            step = QPointF(*vec)                                   # pixels per mm along the axis
            norm = math.hypot(step.x(), step.y()) or 1.0
            n = QPointF(-step.y(), step.x()) / norm
            p.setPen(QPen(color, 2))
            p.drawLine(neg, pos)
            reach = max(image.width(), image.height()) / norm      # mm to the farthest edge
            for k in range(10, int(reach) + 1, 10):                # a tick every 10 mm, longer every 50 mm
                s = 6.0 if k % 50 == 0 else 3.0
                for t in (c + step * float(k), c - step * float(k)):
                    if 0.0 <= t.x() <= image.width() and 0.0 <= t.y() <= image.height():
                        p.drawLine(t - n * s, t + n * s)
            u = (pos - c) / (math.hypot((pos - c).x(), (pos - c).y()) or 1.0)
            if abs(u.x()) >= abs(u.y()):                           # mostly horizontal: label at that edge, above
                _label(p, pos - u * 6.0 + QPointF(0, -10), name, color, anchor="left" if u.x() < 0 else "right")
            else:                                                  # mostly vertical: label beside, at that edge
                _label(p, pos - u * (6.0 if u.y() < 0 else h) + QPointF(8, 6 if u.y() < 0 else 0), name, color)
    p.setPen(QPen(yellow, 2))
    p.drawEllipse(c, 4, 4)            # camera centre (no label: the axes cross there)
    if not overlay:
        p.end()
        return image
    lines = []
    g = overlay.get("gripper_from_camera_mm")
    if g is not None:
        lines.append((f"Tâm gripper so với tâm camera: X {g[0]:+.1f}  Y {g[1]:+.1f} mm", white))
    if d is not None:
        fx, fy = QPointF(*overlay["disc_on_x"]), QPointF(*overlay["disc_on_y"])
        p.setPen(QPen(magenta, 1.5))
        _dashed(p, d, fx)
        _dashed(p, d, fy)
        p.setBrush(magenta)
        for f in (fx, fy):
            p.drawEllipse(f, 2.5, 2.5)
        p.drawEllipse(d, 1.5, 1.5)
        p.setBrush(QColor(0, 0, 0, 0))
        p.setPen(QPen(magenta, 2))
        p.drawEllipse(d, 5, 5)
        # X at its foot, on the far side of the X axis; Y at its foot, on the far side of the Y axis
        _label(p, QPointF(fx.x() + sx * 4, fx.y() + (h + 2 if sy < 0 else -8)), f"X {rel[0]:+.1f}", magenta,
               anchor="left" if sx > 0 else "right")
        y_base = min(fy.y() + 6, c.y() - 8) if sy < 0 else max(fy.y() + 6, c.y() + h + 2)
        _label(p, QPointF(fy.x() - sx * 8, y_base), f"Y {rel[1]:+.1f}", magenta, anchor="left" if sx < 0 else "right")
        lines.append((f"Vật so với tâm camera: X {rel[0]:+.1f}  Y {rel[1]:+.1f} mm", magenta))
    if bare is not None:
        p.setPen(QPen(magenta, 2))
        p.drawEllipse(bare, 5, 5)
    if overlay.get("pose_note"):
        lines.append((overlay["pose_note"], QColor(255, 150, 0)))
    pick = overlay.get("pick_tcp")
    if pick:
        lines.append((f"GẮP: X {pick[0]:.1f}  Y {pick[1]:.1f}  Z {pick[2]:.1f}", white))
    tilt = overlay.get("axes_tilt_deg")
    if tilt is not None:
        lines.append((f"Trục robot lệch trục ảnh: X {tilt[0]:.1f}°  Y {tilt[1]:.1f}°", QColor(200, 200, 200)))
    if overlay.get("verified") is False:
        lines.append(("HIỆU CHUẨN CHƯA KIỂM CHỨNG", QColor(255, 150, 0)))
    if lines:
        _info_box(p, QPointF(8, image.height() - 14 - h * len(lines)), lines)
    p.end()
    return image
