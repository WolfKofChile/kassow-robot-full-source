"""Tab "Quy trình": build step lists, teach points and tray slots.

Edits a copy in memory; nothing is written until "Lưu" (points included),
except tray slots, which are shared by every list and saved when taught. All
robot motion (point/slot tests, the lift of "Lưu ô") asks first and goes
through ``ros.processes``.
"""

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QComboBox, QFrame, QGridLayout, QHBoxLayout, QInputDialog, QMessageBox, QSizePolicy, QVBoxLayout, QWidget,
)

from ..processes.files import DataFileError
from ..processes.model import KINDS, POINT_TYPES, TITLES, Process, full_steps, head_steps, new_step, step_title
from ..processes.store import check_name
from ..settings.process import (
    LIFT_STEP_MM, TEST_JOINT_SPEED_DEG_S, TRAY_LIFT_MM, WAIT_STEP_SEC,
)
from .status_panel import process_is_busy
from .theme import ACCENT, BORDER, DANGER, SURFACE, SURFACE_2, TEXT_MUTED, button, card, label, set_state

STEP_GROUPS = (
    ("Gắp và đặt (tự nâng lên sau khi xong)", ("camera_pick", "tray_place", "camera_mold", "tray_take", "mold_drop")),
    ("Di chuyển", ("point_joint", "point_linear", "lift", "home")),
    ("Gripper và chờ", ("open_gripper", "close_gripper", "wait")),
)


def _narrow(btn):
    """The column decides the width: the tab column is only TOOL_COLUMN_PX wide."""
    btn.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
    return btn


def _row(*items, spacing=6):
    row = QHBoxLayout()
    row.setSpacing(spacing)
    for item in items:
        widget, stretch = item if isinstance(item, tuple) else (item, 0)
        if widget is None:
            row.addStretch(1)
        else:
            row.addWidget(widget, stretch)
    return row


class _Frame(QFrame):
    """One clickable row of a list."""

    def __init__(self, edge=BORDER, fill=SURFACE_2, on_click=None):
        super().__init__()
        self.setObjectName("StepRow")
        self.setStyleSheet(f"QFrame#StepRow{{background:{fill};border:1px solid {edge};border-radius:8px;}}")
        self.on_click = on_click
        if on_click:
            self.setCursor(Qt.PointingHandCursor)
        self.lay = QVBoxLayout(self)
        self.lay.setContentsMargins(10, 7, 10, 7)
        self.lay.setSpacing(6)

    def mousePressEvent(self, event):
        super().mousePressEvent(event)
        if self.on_click:
            self.on_click()


class ProcessEditor(QWidget):
    def __init__(self, ros, parent=None, on_saved=None):
        super().__init__(parent)
        self.ros, self.on_saved = ros, on_saved or (lambda _name: None)
        self.process, self._saved = None, None      # working copy, and the file contents it came from
        self.selected = None                        # ("step", index) | ("point", name) | ("slot", name)
        self._status, self._busy, self._slots_seen, self._go_seen = {}, False, None, None

        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(10)
        frame, lay = card("Quy trình")
        self.box = QComboBox()
        self.box.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.box.activated.connect(lambda _i: self.open(self.box.currentText()))
        lay.addWidget(self.box)
        self.new_button, self.copy_button = button("Mới", None, "sm"), button("Nhân bản", None, "sm")
        self.save_button, self.delete_button = button("Lưu", "primary", "sm"), button("Xóa", "ghost", "sm")
        for btn, action in ((self.new_button, self.new), (self.copy_button, self.duplicate),
                            (self.save_button, self.save), (self.delete_button, self.delete)):
            btn.clicked.connect(lambda _=False, a=action: a())
        lay.addLayout(_row(*[(b, 1) for b in (self.new_button, self.copy_button, self.save_button, self.delete_button)]))
        self.message = label("", "Banner", wrap=True)
        self.message.hide()
        lay.addWidget(self.message)
        root.addWidget(frame)

        self.body = QWidget()
        body = QVBoxLayout(self.body)
        body.setContentsMargins(0, 0, 0, 0)
        body.setSpacing(10)
        frame, lay = card("Các bước", spacing=6)
        self.kind_label = label("", "Caption")
        lay.addWidget(self.kind_label)
        self.step_rows = QVBoxLayout()
        self.step_rows.setSpacing(6)
        lay.addLayout(self.step_rows)
        self.add_button = button("+  Thêm bước")
        self.add_button.clicked.connect(lambda: self.add_box.setVisible(self.add_box.isHidden()))
        lay.addWidget(self.add_button)
        self.add_box = QWidget()
        add = QVBoxLayout(self.add_box)
        add.setContentsMargins(0, 0, 0, 0)
        self.add_buttons = {}
        for title, kinds in STEP_GROUPS:
            add.addWidget(label(title, "Caption"))
            grid = QGridLayout()
            grid.setSpacing(6)
            for i, kind in enumerate(kinds):
                btn = _narrow(button(TITLES[kind] + (" … giây" if kind == "wait" else ""), None, "sm"))
                btn.clicked.connect(lambda _=False, k=kind: self.add_step(k))
                grid.addWidget(btn, i // 2, i % 2)
                self.add_buttons[kind] = btn
            add.addLayout(grid)
        self.add_box.hide()
        lay.addWidget(self.add_box)
        self.issue = label("", "Banner", wrap=True)
        set_state(self.issue, "bad")
        lay.addWidget(self.issue)
        body.addWidget(frame)

        frame, lay = card("Điểm của list này", spacing=6)
        self.point_rows = QVBoxLayout()
        self.point_rows.setSpacing(6)
        lay.addLayout(self.point_rows)
        self.point_button = button("+  Lưu vị trí hiện tại thành điểm mới")
        self.point_button.clicked.connect(lambda: self.save_point())
        lay.addWidget(self.point_button)
        body.addWidget(frame)

        frame, lay = card("Ô khay (dùng chung)", spacing=6)
        self.slot_rows = QVBoxLayout()
        self.slot_rows.setSpacing(6)
        lay.addLayout(self.slot_rows)
        self.slot_button = button("+  Lưu ô mới ở vị trí hiện tại")
        self.slot_button.setToolTip("Kẹp vật từ khuôn, hạ tới khi vật vừa chạm khay.")
        self.slot_button.clicked.connect(lambda: self.save_slot())
        lay.addWidget(self.slot_button)
        body.addWidget(frame)
        root.addWidget(self.body)
        root.addStretch(1)
        self.reload()

    # ------------------------------------------------------------------ lists
    def dirty(self, name=None):
        if self.process is None or (name is not None and name != self.process.name):
            return False
        return self.process.to_dict() != self._saved

    def reload(self, name=None):
        """Re-read the list of lists and open ``name`` (or the first one), dropping unsaved edits."""
        names = self.ros.processes.names()
        self.box.clear()
        self.box.addItems(names)
        wanted = name if name in names else (names[0] if names else None)
        self.process = self._saved = self.selected = None
        if wanted is not None:
            self.box.setCurrentText(wanted)
            self.process, reason = self.ros.processes.load(wanted)
            if self.process is None:
                self._show(f"Không mở được: {reason}", "bad")
            else:
                self._saved = self.process.to_dict()
        self.rebuild()

    def _keep_edits(self):
        """Ask before unsaved edits are lost. True = stay here."""
        if not self.dirty():
            return False
        return QMessageBox.question(
            self, "Bỏ thay đổi?", f"List “{self.process.name}” có thay đổi chưa lưu. Bỏ các thay đổi đó?",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes

    def open(self, name):
        if self.process is not None and name == self.process.name:
            return
        if self._keep_edits():
            self.box.setCurrentText(self.process.name)
            return
        self._show("")
        self.reload(name)

    def new(self):
        if self._keep_edits():
            return
        name, ok = QInputDialog.getText(self, "List mới", "Tên list:")
        if not ok:
            return
        try:
            name = check_name(name)
        except DataFileError as exc:
            return self._show(str(exc), "bad")
        if name in self.ros.processes.names():
            return self._show(f"đã có list “{name}”", "bad")
        texts = list(KINDS.values())
        text, ok = QInputDialog.getItem(self, "List mới", "Loại:", texts, 0, False)
        if not ok:
            return
        kind = list(KINDS)[texts.index(text)]
        ok, reason = self.ros.processes.save(Process(name, kind, [new_step("home")]))
        if self._result(ok, reason, f"Đã tạo list “{name}”"):
            self.reload(name)
            self.on_saved(name)

    def duplicate(self):
        if self.process is None or self._keep_edits():
            return
        saved, reason = self.ros.processes.load(self.process.name)
        if saved is None:
            return self._show(reason, "bad")
        ok, result = self.ros.processes.duplicate(saved)
        if self._result(ok, result, "Đã nhân bản"):
            self.reload(result.name)
            self.on_saved(result.name)

    def save(self):
        if self.process is None:
            return
        ok, reason = self.ros.processes.save(self.process)
        if self._result(ok, reason, "Đã lưu"):
            self._saved = self.process.to_dict()
            self.rebuild()
            self.on_saved(self.process.name)

    def delete(self):
        name = self.box.currentText()
        if not name or QMessageBox.question(
                self, "Xóa list?", f"Xóa list “{name}”?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
            return
        ok, reason = self.ros.processes.delete(name)
        if self._result(ok, reason, f"Đã xóa “{name}”"):
            self.reload()
            self.on_saved(self.process.name if self.process else "")

    # ------------------------------------------------------------------ steps
    def _pick_point(self, current=""):
        names = list(self.process.points)
        if not names:
            self._show("list này chưa có điểm nào: lưu điểm ở thẻ “Điểm của list này” trước", "bad")
            return None
        name, ok = QInputDialog.getItem(self, "Chọn điểm", "Điểm:", names,
                                        names.index(current) if current in names else 0, False)
        return name if ok else None

    def add_step(self, kind):
        if self.process is None:
            return
        step = new_step(kind)
        if kind in POINT_TYPES:
            step["point"] = self._pick_point()
            if step["point"] is None:
                return
        steps = self.process.steps
        if self.selected and self.selected[0] == "step":
            index = self.selected[1] + 1
        else:   # nothing selected: before a final "Về HOME"
            index = len(steps) - 1 if steps and steps[-1]["type"] == "home" else len(steps)
        steps.insert(index, step)
        self.selected = ("step", index)
        self.rebuild()

    def edit_step(self, index):
        step = self.process.steps[index]
        if step["type"] in POINT_TYPES:
            value = self._pick_point(step.get("point", ""))
            if value is not None:
                step["point"] = value
        elif step["type"] in ("wait", "lift"):
            key, (low, high), text = (("seconds", WAIT_STEP_SEC, "Số giây:") if step["type"] == "wait"
                                      else ("mm", LIFT_STEP_MM, "Nâng (mm):"))
            value, ok = QInputDialog.getDouble(self, TITLES[step["type"]], text, float(step[key]), low, high, 1)
            if ok:
                step[key] = float(value)
        self.rebuild()

    def move_step(self, index, delta):
        steps, other = self.process.steps, index + delta
        if 0 <= other < len(steps):
            steps[index], steps[other] = steps[other], steps[index]
            self.selected = ("step", other)
            self.rebuild()

    def delete_step(self, index):
        del self.process.steps[index]
        self.selected = None
        self.rebuild()

    # ------------------------------------------------------------------ points and slots
    def save_point(self, name=None):
        if self.process is None:
            return
        if name is None:
            n = 1
            while f"Điểm {n}" in self.process.points:
                n += 1
            name, ok = QInputDialog.getText(self, "Điểm mới", "Tên điểm:", text=f"Điểm {n}")
            name = name.strip()
            if not ok or not name:
                return
            if name in self.process.points:
                return self._show(f"đã có điểm “{name}”", "bad")
        elif not self._ask("Dạy lại điểm?", f"Ghi đè điểm “{name}” bằng vị trí hiện tại của robot?"):
            return
        pose, reason = self.ros.processes.capture_pose()
        if pose is None:
            return self._show(f"Chưa lưu điểm: {reason}", "bad")
        self.process.points[name] = pose
        self.selected = ("point", name)
        self.rebuild()
        self._show(f"Đã ghi điểm “{name}”. Bấm Lưu để giữ lại.", "warn")

    def rename_point(self, name):
        new, ok = QInputDialog.getText(self, "Đổi tên điểm", "Tên mới:", text=name)
        new = new.strip()
        if not ok or not new or new == name:
            return
        if new in self.process.points:
            return self._show(f"đã có điểm “{new}”", "bad")
        self.process.points = {new if key == name else key: pose for key, pose in self.process.points.items()}
        for step in self.process.steps:
            if step.get("point") == name:
                step["point"] = new
        self.selected = ("point", new)
        self.rebuild()

    def delete_point(self, name):
        if any(step.get("point") == name for step in self.process.steps):
            return self._show(f"điểm “{name}” đang được một bước dùng", "bad")
        if self._ask("Xóa điểm?", f"Xóa điểm “{name}”?"):
            del self.process.points[name]
            self.selected = None
            self.rebuild()

    def test_point(self, name):
        if self._ask("Chạy thử điểm?", f"MoveJoint tới “{name}” ({TEST_JOINT_SPEED_DEG_S:g}°/s)?"):
            self._result(*self.ros.processes.test_point(self.process.points[name]), "Đang chạy thử")

    def save_slot(self, name=None):
        target = name or self.ros.processes.tray.next_name()
        if self._ask(f"Lưu ô {target}?", f"{'Ghi đè ô ' + target + '.' if name else 'Ô mới ' + target + '.'}\n"
                     "Robot đang ở đúng độ cao kẹp?\n"
                     f"Robot nâng thẳng {TRAY_LIFT_MM:g} mm rồi lưu. Chạy?"):
            self._result(*self.ros.processes.teach_slot(name), f"Đang nâng để lưu ô {target}…")

    def test_slot(self, name, part="place"):
        take = part == "take"
        offset = self.ros.processes.import_grip.offset
        height = (f"Z lấy (Z đặt {offset:+.1f} mm)" if take and offset is not None else "Z đặt")
        if self._ask(f"Thử {'lấy' if take else 'đặt'} ở ô {name}?",
                     f"Tới trên ô, hạ tới {height}, nâng lên. Gripper không động. Chạy?"):
            self._result(*self.ros.processes.test_slot(name, part), "Đang chạy thử")

    def teach_tray_grip(self, name):
        """Z lấy - Z đặt from where the robot stands (no motion); the operator closed the gripper first."""
        processes = self.ros.processes
        offset, reason = processes.take_offset_preview(name)
        if offset is None:
            return self._show(f"Từ chối: {reason}", "bad")
        old = processes.import_grip.offset
        warn = ("\nChênh lệch khác lần trước: độ cao thả khi Nhập phải dạy lại."
                if old is not None and abs(old - offset) > 1e-9 else "")
        if self._ask("Dạy kiểu kẹp khay?",
                     f"Ô {name}: Z lấy = Z đặt {offset:+.2f} mm. Lưu?{warn}"):
            self._result(*processes.teach_take_offset(name, expected=offset), f"Đã lưu chênh lệch {offset:+.2f} mm")
            self.rebuild()

    def delete_slot(self, name):
        if self._ask("Xóa ô khay?", f"Xóa ô {name} (dùng chung cho mọi list)?"):
            self._result(*self.ros.processes.delete_slot(name), f"Đã xóa ô {name}")
            self.rebuild()

    # ------------------------------------------------------------------ view
    def _ask(self, title, text):
        return QMessageBox.question(self, title, text, QMessageBox.Yes | QMessageBox.No,
                                    QMessageBox.No) == QMessageBox.Yes

    def _result(self, ok, reason, done):
        self._show(done if ok else f"Từ chối: {reason}", "ok" if ok else "bad")
        return ok

    def _show(self, text, state="idle"):
        self.message.setText(text[:1].upper() + text[1:])
        set_state(self.message, state)
        self.message.setVisible(bool(text))

    @staticmethod
    def _clear(layout):
        while layout.count():
            widget = layout.takeAt(0).widget()
            if widget is not None:
                widget.hide()
                widget.deleteLater()

    def _toggle(self, key):
        self.selected = None if self.selected == key else key
        self.rebuild()

    def _actions(self, *items):
        buttons = []
        for text, variant, action, enabled in items:
            btn = _narrow(button(text, variant, "sm"))
            btn.setEnabled(enabled)
            btn.clicked.connect(lambda _=False, a=action: a())
            buttons.append((btn, 1))
        return _row(*buttons)

    def rebuild(self):
        for layout in (self.step_rows, self.point_rows, self.slot_rows):
            self._clear(layout)
        process = self.process
        for widget in (self.copy_button, self.add_button, self.point_button):
            widget.setEnabled(process is not None)
        self.delete_button.setEnabled(bool(self.box.currentText()))
        dirty = self.dirty()
        self.save_button.setEnabled(dirty)
        self.save_button.setText("Lưu *" if dirty else "Lưu")
        self.issue.hide()
        if process is not None:
            self.kind_label.setText(f"Loại: {KINDS[process.kind]}" + (" · có thay đổi chưa lưu" if dirty else ""))
            self._build_steps(process)
            for name, pose in process.points.items():
                self._build_taught(self.point_rows, "point", name, pose, (
                    ("Dạy lại", "primary", lambda n=name: self.save_point(n), True),
                    ("Chạy thử", None, lambda n=name: self.test_point(n), True),
                    ("Đổi tên", None, lambda n=name: self.rename_point(n), True),
                    ("Xóa", "ghost", lambda n=name: self.delete_point(n), True)))
        tray = self.ros.processes.tray
        self._slots_seen = tray.slots
        self.slot_button.setText(f"+  Lưu ô {tray.next_name()} ở vị trí hiện tại")
        grip = self.ros.processes.import_grip
        offset = grip.offset
        for name, slot in tray.slots.items():
            z = slot["grip"]["tcp"]["pos"][2]
            note = (f"Z đặt {z:.1f} · Z lấy {z + offset:.1f} ({offset:+.1f}"
                    + (f", dạy ở {grip.data.get('taught_slot')}" if grip.data.get("taught_slot") else "") + ")"
                    if offset is not None else f"Z đặt {z:.1f} · Z lấy: chưa dạy kiểu kẹp khay")
            self._build_taught(self.slot_rows, "slot", name, slot["grip"], (
                ("Dạy lại", "primary", lambda n=name: self.save_slot(n), True),
                ("Thử đặt", None, lambda n=name: self.test_slot(n, "place"), True),
                ("Thử lấy", None, lambda n=name: self.test_slot(n, "take"), offset is not None),
                ("Xóa", "ghost", lambda n=name: self.delete_slot(n), True)),
                extra=((f"Dạy kiểu kẹp khay ở {name}", None, lambda n=name: self.teach_tray_grip(n), True),),
                note=note)

    def _build_steps(self, process):
        issues = self.ros.processes.check(process)
        bad = {issue.step for issue in issues}
        head = len(head_steps(process.kind))
        for number, step in enumerate(full_steps(process), 1):
            fixed, index = bool(step.get("fixed")), number - 1 - head
            selected = self.selected == ("step", index) and not fixed
            frame = _Frame(DANGER if number in bad else ACCENT if selected else BORDER,
                           SURFACE if fixed else SURFACE_2,
                           None if fixed else (lambda i=index: self._toggle(("step", i))))
            title = label(step_title(step), "SectionLabel")
            if fixed:
                title.setStyleSheet(f"color:{TEXT_MUTED};")
            count = label(str(number), "JointName")
            count.setFixedWidth(16)
            frame.lay.addLayout(_row(count, title, None, label("cố định" if fixed else "", "Caption")))
            if selected:
                editable = step["type"] in POINT_TYPES or step["type"] in ("wait", "lift")
                frame.lay.addLayout(self._actions(
                    ("↑", None, lambda i=index: self.move_step(i, -1), index > 0),
                    ("↓", None, lambda i=index: self.move_step(i, 1), index < len(process.steps) - 1),
                    ("Sửa", None, lambda i=index: self.edit_step(i), editable),
                    ("Xóa", "ghost", lambda i=index: self.delete_step(i), True)))
            self.step_rows.addWidget(frame)
        if issues:
            self.issue.setText(f"{issues[0]}. Chưa chạy được.")
            self.issue.show()

    def _build_taught(self, layout, kind, name, pose, actions, extra=None, note=None):
        selected = self.selected == (kind, name)
        frame = _Frame(ACCENT if selected else BORDER, on_click=lambda: self._toggle((kind, name)))
        xyz = "  ".join(f"{v:.1f}" for v in pose["tcp"]["pos"])
        frame.lay.addLayout(_row(label(name, "SectionLabel"), None, label(xyz, "StepTime")))
        if note and selected:
            frame.lay.addWidget(label(note, "Caption", wrap=True))
        if selected:
            frame.lay.addLayout(self._actions(*actions))
            if extra:
                frame.lay.addLayout(self._actions(*extra))
        layout.addWidget(frame)

    def render(self, status):
        status = status or {}
        busy = process_is_busy(status) or status.get("command_owner") is not None
        if busy != self._busy:
            self._busy = busy
            for widget in (self.body, self.box, self.new_button, self.copy_button, self.save_button, self.delete_button):
                widget.setEnabled(not busy)
            if not busy:
                self.rebuild()
        go = status.get("go_to") or {}
        if go.get("kind") == "slot" and (go.get("seq"), go.get("state")) != self._go_seen:
            self._go_seen = (go.get("seq"), go.get("state"))
            if go.get("state") == "done":
                self._show("Xong", "ok")
            elif go.get("state") == "failed":
                self._show(f"Không xong: {go.get('reason')}", "bad")
        if self.ros.processes.tray.slots is not self._slots_seen:
            self.rebuild()
