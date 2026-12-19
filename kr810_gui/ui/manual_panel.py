"""Manual tab: HOME / gripper, and one card where jog, BASE step and "Đi tới" share a row per joint or axis.

Presentation only: every command goes through the backend's public API, which
owns all gates (spec docs/superpowers/specs/2026-12-11-manual-go-to-design.md).
"""

import re

from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtWidgets import (
    QDoubleSpinBox, QGridLayout, QHBoxLayout, QLineEdit, QMessageBox, QSizePolicy, QStackedWidget,
    QVBoxLayout, QWidget,
)

from ..robot.go_to import check_joint_target, check_xyz_target, joint_limit_error, plan_legs, xyz_limit_error
from ..settings.motion import (
    DEFAULT_CARTESIAN_SPEED_MM_S, GO_TO_JOINT_SPEED_DEG_S, GO_TO_XYZ_SPEED_MM_S, JOG_KEEPALIVE_MS,
)
from .speed_row import speed_row
from .theme import ACCENT, DANGER, TEXT, TEXT_MUTED, button, card, label, segmented

JOG_SPEED_DEG_S = 10.0
STEPS_MM = ("1", "5", "10", "50")


def xyz_buttons_enabled(status):
    """Step and go-to buttons are usable only while nothing owns or moves the robot."""
    status = status or {}
    return bool(status.get("app_enabled")) and not status.get("motion_busy") and status.get("command_owner") is None


def parse_number(text, decimals):
    """Typed number ("30,5" = "30.5"), or None when it is not exactly one plain number."""
    text = text.replace("°", "").replace("mm", "").replace("−", "-").strip()
    if not re.fullmatch(rf"[+-]?\d+([.,]\d{{0,{decimals}}})?", text):
        return None
    return float(text.replace(",", "."))


class _Box(QLineEdit):
    """Shows the live value until the operator types; then it keeps the typed text.

    No input method: an IME such as ibus-Unikey keeps typed digits as uncommitted pre-edit text, so
    ``textEdited`` never fired and the next live value wiped them. While the box has focus the live
    value is not written into it at all; it is shown again when the box loses focus untyped.
    """

    changed = Signal()

    def __init__(self, suffix, decimals):
        super().__init__("—")
        self.suffix, self.decimals = suffix, decimals
        self.live, self.is_edited, self._painted = None, False, None
        self.setAlignment(Qt.AlignCenter)
        self.setMinimumWidth(92)
        self.setAttribute(Qt.WA_InputMethodEnabled, False)
        self.setInputMethodHints(Qt.ImhFormattedNumbersOnly | Qt.ImhNoPredictiveText)
        self.textEdited.connect(self._typed)
        self.editingFinished.connect(self._finished)
        self.paint(False)

    def focusInEvent(self, event):
        super().focusInEvent(event)
        QTimer.singleShot(0, self.selectAll)

    def _typed(self, text):
        self.is_edited = bool(text.strip())
        self.changed.emit()

    def focusOutEvent(self, event):
        super().focusOutEvent(event)
        if not self.is_edited:
            self._show_live()

    def _finished(self):
        if not self.is_edited:
            self._show_live()

    def set_live(self, value):
        self.live = float(value)
        if not self.is_edited and not self.hasFocus():  # never write into a box the operator is typing in
            self._show_live()

    def _show_live(self):
        text = "—" if self.live is None else f"{self.live:.{self.decimals}f}{self.suffix}"
        if text != self.text():
            self.setText(text)

    def reset(self):
        self.is_edited = False
        self._show_live()
        if self.hasFocus():
            self.selectAll()  # typing replaces the whole value

    def value(self):
        return parse_number(self.text(), self.decimals)

    def paint(self, bad):
        if self._painted == (self.is_edited, bad):  # live updates come many times a second
            return
        self._painted = (self.is_edited, bad)
        self.setStyleSheet(f"border: 2px solid {DANGER if bad else ACCENT}; color: {TEXT}; font-weight: 700;"
                           if self.is_edited else f"border: 2px solid transparent; color: {TEXT_MUTED};")


class _Page(QWidget):
    """One row per name: [−] [box] [+] change."""

    def __init__(self, names, suffix, decimals, speed_text, speed_range, speed_default, speed_suffix, speed_step, top=None):
        super().__init__()
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(8)
        if top is not None:
            lay.addWidget(top)
        self.names, self.suffix, self.decimals = list(names), suffix, decimals
        self.speed = QDoubleSpinBox()
        self.speed.setRange(*speed_range)
        self.speed.setDecimals(1)
        self.speed.setSuffix(speed_suffix)
        self.speed.setKeyboardTracking(False)
        self.speed.setValue(speed_default)
        lay.addWidget(speed_row(speed_text, self.speed, speed_step))
        grid = QGridLayout()
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(5)
        self.boxes, self.deltas, self.buttons = {}, {}, {}
        for row, name in enumerate(self.names):
            self.boxes[name] = _Box(suffix, decimals)
            delta = self.deltas[name] = label("", "Value")
            delta.setFixedWidth(56)
            delta.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            grid.addWidget(label(name, "JointName"), row, 0)
            for col, sign, text in ((1, "-", "−"), (3, "+", "+")):
                b = self.buttons[name + sign] = button(text)
                b.setProperty("jog", "true")
                b.setFixedWidth(62)
                b.setAutoRepeat(False)
                b.setFocusPolicy(Qt.NoFocus)
                grid.addWidget(b, row, col)
            grid.addWidget(self.boxes[name], row, 2)
            grid.addWidget(delta, row, 4)
        grid.setColumnStretch(2, 1)
        lay.addLayout(grid)

    def edited(self):
        return [n for n in self.names if self.boxes[n].is_edited]

    def set_live(self, values):
        for name, value in zip(self.names, values):
            self.boxes[name].set_live(value)

    def live(self):
        values = [b.live for b in self.boxes.values()]
        return None if None in values else values

    def target(self, base):
        """Typed values; an untyped box keeps ``base``. Only valid when no typed box is bad."""
        return [self.boxes[n].value() if self.boxes[n].is_edited else base[i] for i, n in enumerate(self.names)]


class ManualPanel(QWidget):
    def __init__(self, ros, request_home, parent=None):
        super().__init__(parent)
        self.ros = ros
        self._status, self._idle = {}, False
        self._jog = None          # (kind, index, button) while a jog button is held
        self._sent = {}           # box texts of the last go-to, cleared on arrival
        self._go_seen = None
        self._outcome = ""        # refusal / failure text of the last go-to
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(10)

        quick, q = card("Thao tác nhanh")
        row = QHBoxLayout()
        home = button("Về HOME", "primary")
        home.clicked.connect(lambda: request_home())
        open_btn, close_btn = button("Mở gripper"), button("Đóng gripper")
        open_btn.clicked.connect(lambda: ros.gripper_open())
        close_btn.clicked.connect(lambda: ros.gripper_close())
        for b in (home, open_btn, close_btn):
            row.addWidget(b, 1)
        q.addLayout(row)
        root.addWidget(quick)

        move, lay = card("Di chuyển")
        self.page_buttons, self._page_group = segmented((("joint", "Khớp  J1–J7"), ("xyz", "X  Y  Z")), self)
        lay.addLayout(self._segment_row(self.page_buttons))

        top = QWidget()
        tops = QVBoxLayout(top)
        tops.setContentsMargins(0, 0, 0, 0)
        tops.setSpacing(8)
        self.mode_buttons, self._mode_group = segmented((("hold", "Nhấn giữ"), ("step", "Từng bước")), self)
        tops.addLayout(self._segment_row(self.mode_buttons))
        self.step_row = QWidget()
        self.step_buttons, self._step_group = segmented([(v, f"{v} mm") for v in STEPS_MM], self)
        for b in self.step_buttons.values():
            b.setProperty("size", "sm")
        steps = self._segment_row(self.step_buttons)
        steps.setContentsMargins(0, 0, 0, 0)
        self.step_row.setLayout(steps)
        self.step_row.hide()
        tops.addWidget(self.step_row)

        self.pages = {
            "joint": _Page([f"J{i}" for i in range(1, 8)], "°", 2, "Tốc độ Đi tới", GO_TO_JOINT_SPEED_DEG_S, 10.0, " deg/s", 1.0),
            "xyz": _Page("XYZ", " mm", 1, "Tốc độ", GO_TO_XYZ_SPEED_MM_S, DEFAULT_CARTESIAN_SPEED_MM_S, " mm/s", 5.0, top),
        }
        self.stack = QStackedWidget()
        for key, page in self.pages.items():
            self.stack.addWidget(page)
            for i, name in enumerate(page.names):
                page.boxes[name].changed.connect(self._edited)
                page.boxes[name].editingFinished.connect(self._refresh)
                for sign, factor in (("-", -1.0), ("+", 1.0)):
                    b = page.buttons[name + sign]
                    b.pressed.connect(lambda k=key, i=i, s=factor, b=b: self._pressed(k, i, s, b))
                    b.released.connect(self.stop_jog_if_active)
                    b.clicked.connect(lambda _=False, k=key, i=i, s=factor: self._clicked(k, i, s))
        lay.addWidget(self.stack)

        self.message = label("", "Muted", wrap=True)
        self.message.setStyleSheet("color: #fca5a5;")
        lay.addWidget(self.message)
        row = QHBoxLayout()
        self.go_button = button("Đi tới", "primary", "lg")
        self.go_button.clicked.connect(self.confirm_and_go)
        self.clear_button = button("Xóa", "ghost", "lg")
        self.clear_button.clicked.connect(self.clear)
        row.addWidget(self.go_button, 1)
        row.addWidget(self.clear_button)
        lay.addLayout(row)
        self.stop_button = button("Dừng jog", "stop", "sm")
        self.stop_button.clicked.connect(self.stop_jog)
        lay.addWidget(self.stop_button)
        root.addWidget(move)
        root.addStretch(1)

        # Dead-man keep-alive: refreshed only while a jog button is physically held.
        self._keepalive = QTimer(self)
        self._keepalive.setInterval(JOG_KEEPALIVE_MS)
        self._keepalive.timeout.connect(self.keepalive_tick)

        for key, b in self.page_buttons.items():
            b.clicked.connect(lambda _=False, k=key: self.show_page(k))
        for key, b in self.mode_buttons.items():
            b.clicked.connect(lambda _=False, k=key: self._set_mode(k))
        for buttons, key in ((self.page_buttons, "joint"), (self.mode_buttons, "hold"), (self.step_buttons, "5")):
            buttons[key].setChecked(True)
        self.show_page("joint")

    @staticmethod
    def _segment_row(buttons):
        row = QHBoxLayout()
        row.setSpacing(0)
        for b in buttons.values():
            row.addWidget(b, 1)
        return row

    # ------------------------------------------------------------------ state
    def page_key(self):
        return "joint" if self.stack.currentWidget() is self.pages["joint"] else "xyz"

    @property
    def page(self):
        return self.stack.currentWidget()

    def step_mode(self):
        return self.mode_buttons["step"].isChecked()

    def show_page(self, key):
        self.stop_jog_if_active()
        self.clear()
        # The card is as tall as the visible page, not as the tallest one.
        for name, page in self.pages.items():
            page.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Preferred if name == key else QSizePolicy.Ignored)
        self.stack.setCurrentWidget(self.pages[key])
        self._refresh()

    def _set_mode(self, _key):
        self.stop_jog_if_active()
        self.step_row.setVisible(self.step_mode())
        self._refresh()

    def clear(self):
        self._outcome = ""
        for page in self.pages.values():
            for box in page.boxes.values():
                box.reset()
        self._refresh()

    def _edited(self):
        self._outcome = ""
        self._refresh()

    def update_joints(self, joints):
        self.pages["joint"].set_live(joints)
        if self.page_key() == "joint":
            self._refresh()

    def render(self, status):
        self._status, self._idle = status, xyz_buttons_enabled(status)
        tcp = status.get("tcp_pos") or []
        if len(tcp) >= 3:
            self.pages["xyz"].set_live(tcp[:3])
        go = status.get("go_to") or {}
        seen = (go.get("seq"), go.get("state"))
        if self._go_seen is not None and seen != self._go_seen:
            if go.get("state") == "done":
                self._outcome = ""
                for (key, name), text in self._sent.items():
                    if self.pages[key].boxes[name].text() == text:
                        self.pages[key].boxes[name].reset()
                self._sent = {}
            elif go.get("state") == "failed":
                self._outcome = f"Không tới được: {go.get('reason', '')}"
        self._go_seen = seen
        self._refresh()

    def _errors(self, page):
        """``{name: reason}`` of the typed boxes, plus the target check of the whole page."""
        errors, live = {}, page.live()
        for i, name in enumerate(page.names):
            box = page.boxes[name]
            if not box.is_edited:
                continue
            value = box.value()
            if value is None:
                error = f"{name}: cần một số, tối đa {page.decimals} chữ số lẻ"
            elif page is self.pages["joint"]:
                error = joint_limit_error(i, value)
            else:
                error = xyz_limit_error(i, live[i], value) if live else "chưa có vị trí TCP"
            if error:
                errors[name] = error
        if not errors and page.edited():
            if live is None:
                errors[""] = "chưa có vị trí hiện tại"
            elif page is self.pages["xyz"]:
                ok, reason = check_xyz_target(live, page.target(live), page.speed.value())
                if not ok:
                    errors[""] = reason
        return errors

    def _refresh(self):
        page = self.page
        errors, edited = self._errors(page), page.edited()
        for name in page.names:
            box, delta = page.boxes[name], page.deltas[name]
            box.paint(name in errors)
            value = box.value() if box.is_edited else None
            delta.setText("" if value is None or box.live is None else f"{value - box.live:+.1f}")
            color = "#fca5a5" if name in errors else "#93c5fd"
            if delta.property("shade") != color:
                delta.setProperty("shade", color)
                delta.setStyleSheet(f"color: {color}; font-size: 12px;")
        text = next(iter(errors.values()), "") or self._outcome
        if not text and edited and not self._status.get("app_enabled"):
            text = "Bật ĐIỀU KHIỂN để đi tới."
        self.message.setText(text)
        self.message.setVisible(bool(text))
        unit = "khớp" if page is self.pages["joint"] else "trục"
        if not self._idle and (self._status.get("go_to") or {}).get("state") == "running":
            self.go_button.setText("Đang đi…")
        else:
            self.go_button.setText(f"Đi tới  ({len(edited)} {unit})" if edited else "Đi tới")
        self.go_button.setEnabled(bool(edited) and not errors and self._idle)
        self.clear_button.setEnabled(bool(edited))
        # Jog buttons stay enabled: disabling a held button would lose its release.
        stepping = page is self.pages["xyz"] and self.step_mode()
        for b in page.buttons.values():
            b.setEnabled(self._idle or not stepping)

    # ------------------------------------------------------------------ jog / step
    def _pressed(self, key, index, sign, source):
        if key == "xyz" and self.step_mode():
            return
        self._jog = (key, index, source)
        if key == "joint":
            self.ros.jog_joint(index, sign * JOG_SPEED_DEG_S)
        else:
            self.ros.jog_linear(index, sign * float(self.pages["xyz"].speed.value()))
        self._keepalive.start()

    def _clicked(self, key, index, sign):
        if key != "xyz" or not self.step_mode() or not self._idle:
            return
        size = next(float(v) for v, b in self.step_buttons.items() if b.isChecked())
        delta = [0.0, 0.0, 0.0]
        delta[index] = sign * size
        self._idle = False  # grey out at once; the next status keeps or frees the buttons
        self._refresh()
        self.ros.cartesian_step(dx_mm=delta[0], dy_mm=delta[1], dz_mm=delta[2],
                                speed_mm_s=float(self.pages["xyz"].speed.value()), mode="linear")

    def keepalive_tick(self):
        if self._jog is None:
            self._keepalive.stop()
            return
        key, index, source = self._jog
        if not source.isDown():  # a missed release event must not keep the jog alive
            self.stop_jog()
            return
        alive = self.ros.jog_keepalive if key == "joint" else self.ros.jog_linear_keepalive
        if not alive(index):
            self._keepalive.stop()

    def stop_jog(self):
        self._keepalive.stop()
        self._jog = None
        self.ros.stop_jog()

    def stop_jog_if_active(self):
        if self._jog is not None:
            self.stop_jog()

    # ------------------------------------------------------------------ go to
    def confirm_and_go(self):
        """Freeze the numbers, ask, then send exactly the frozen numbers."""
        self.stop_jog_if_active()
        key, page = self.page_key(), self.page
        speed, edited = float(page.speed.value()), page.edited()
        if not edited or self._errors(page):
            return
        if key == "joint":
            start = self.ros.get_current_joint()
            target = page.target(start)
            ok, reason = check_joint_target(target, speed)
        else:
            pose = self.ros.get_current_tcp_pose()
            if pose is None:
                return self._refused("chưa có vị trí TCP")
            start, rot = list(pose["pos"]), list(pose["rot"])
            target = page.target(start)
            ok, reason = check_xyz_target(start, target, speed)
        if not ok:
            return self._refused(reason)
        sent = {(key, n): page.boxes[n].text() for n in edited}
        lines = [f"{n}:  {a:.{page.decimals}f} → {b:.{page.decimals}f}{page.suffix}"
                 for n, a, b in zip(page.names, start, target) if n in edited]
        if key == "joint":
            lines += ["", f"Tốc độ {speed:.1f} deg/s", "MoveJoint đi cong, không tránh va chạm."]
        else:
            lines += ["", f"Đường đi: {self._legs_text(start, target)}", f"Tốc độ {speed:.1f} mm/s, giữ hướng tool",
                      "Không tránh va chạm."]
        answer = QMessageBox.question(self, "Đi tới?", "\n".join(lines),
                                      QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if answer != QMessageBox.Yes:
            return
        self._outcome, self._sent = "", sent
        if key == "joint":
            ok, reason = self.ros.go_to_joints(target, speed, start)
        else:
            ok, reason = self.ros.go_to_xyz(target, speed, start, rot)
        if not ok:
            self._refused(reason)

    @staticmethod
    def _legs_text(start, target):
        legs = plan_legs(start, target)
        z = "hạ Z" if target[2] < start[2] else "nâng Z"
        if len(legs) == 1:
            return "một đoạn thẳng"
        return f"X/Y trước, rồi {z}" if z == "hạ Z" else f"{z} trước, rồi X/Y"

    def _refused(self, reason):
        self._outcome = f"Không gửi: {reason}"
        self._refresh()
