"""Tab "Vận hành": choose a list (and the warehouse cell), see the tray, start.

Presentation only: ``ros.processes`` (application/process_control.py) owns every
gate and refuses a start by itself; this panel greys buttons out, asks for
confirmation (default "Không") and shows reasons.
"""

import math
import time

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QComboBox, QDoubleSpinBox, QFrame, QGridLayout, QHBoxLayout, QMessageBox, QScrollArea, QSpinBox, QVBoxLayout,
    QWidget,
)

from ..application.process_control import KIND_VERB
from ..processes.model import KINDS
from ..processes.tray import EMPTY, FULL, UNKNOWN
from ..processes.warehouse import MODE_APP
from ..settings.camera_pick import SPEED_LIMITS
from ..settings.process import SPEED_PRESETS, WAREHOUSE_CELL_NUMBERS
from .readiness import evaluate_readiness
from .readiness_panel import ReadinessPanel
from .speed_row import preset_row, speed_row
from .status_panel import FAULT_STATES, STOPPING_STATES, process_is_busy
from .theme import button, card, label, repolish, segmented, set_state

PLAN_RECHECK_SEC = 1.0
SLOT_TEXT = {EMPTY: "trống", FULL: "có hàng", UNKNOWN: "chưa rõ"}
SLOT_STATE = {EMPTY: "idle", FULL: "ok", UNKNOWN: "warn"}
SPEED_ROWS = (("joint_deg_s", "MoveJoint", "°/s", 1.0), ("linear_mm_s", "MoveLinear", "mm/s", 5.0),
              ("descent_mm_s", "Hạ xuống", "mm/s", 5.0))
FAULT_HELP = "Lấy vật ra, nâng tay lên, Về HOME, rồi RESET."


def effective_speed_text(joint_deg_s, linear_mm_s, master_speed_pct):
    """Operator hint: the Teach Pendant Master Speed scales the app's speeds (display only)."""
    try:
        pct = float(master_speed_pct)
    except (TypeError, ValueError):
        pct = math.nan
    if not math.isfinite(pct) or pct < 0.0:
        return "Master Speed chưa rõ"
    scale = pct / 100.0
    return (f"Thực tế ≈ {float(joint_deg_s) * scale:.1f} deg/s · {float(linear_mm_s) * scale:.1f} mm/s  "
            f"(Master {pct:.0f}%)")


def _fit(box):
    """A long item name must not widen the tab."""
    box.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
    box.setMinimumContentsLength(8)
    return box


class RunPanel(QWidget):
    def __init__(self, ros, parent=None, *, open_list=None, open_warehouse=None, is_dirty=None, log=None):
        super().__init__(parent)
        self.ros = ros
        self.open_list = open_list or (lambda _name: None)
        self.is_dirty = is_dirty or (lambda _name: False)
        self.log = log or (lambda _text: None)
        self._status = {}
        self._plan = (None, "")
        self._plan_key, self._plan_at = None, 0.0
        self._refusal = ""

        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(8)
        panel = QWidget(self)
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 6, 0)
        layout.setSpacing(10)
        self.readiness_panel = ReadinessPanel(panel)
        layout.addWidget(self.readiness_panel.frame)

        # --- What to run ---------------------------------------------------
        self.work_card, work = card("Công việc")
        self.kind_buttons, self._kind_group = segmented(
            (("export", "XUẤT HÀNG"), ("import", "NHẬP HÀNG"), ("normal", "KHÁC")), panel)
        row = QHBoxLayout()
        row.setSpacing(0)
        for btn in self.kind_buttons.values():
            btn.clicked.connect(self.refresh_lists)
            row.addWidget(btn, 1)
        self.kind_buttons["export"].setChecked(True)
        work.addLayout(row)
        grid = QGridLayout()
        grid.setColumnStretch(1, 1)
        # Warehouse cell: side + number; station letter/number come from tab MQTT → Kho.
        self.cell_label = label("Ô kho", "RowLabel")
        self.side_buttons, self._side_group = segmented((("L", "Trái"), ("R", "Phải")), panel)
        self.cell_number = QSpinBox()
        self.cell_number.setRange(*WAREHOUSE_CELL_NUMBERS)
        self.cell_number.setFixedWidth(64)
        self.cell_name = label("", "BigValue")
        cell_row = QHBoxLayout()
        cell_row.setSpacing(0)
        for btn in self.side_buttons.values():
            btn.clicked.connect(self._cell_changed)
            cell_row.addWidget(btn)
        cell_row.addSpacing(8)
        cell_row.addWidget(self.cell_number)
        cell_row.addSpacing(10)
        cell_row.addWidget(self.cell_name, 1)
        self.station_button = button("Sửa trạm", "ghost", "sm")
        self.station_button.clicked.connect(lambda: (open_warehouse or (lambda: None))())
        self.messages_label = label("", "StepTime", wrap=True)
        self.list_box = _fit(QComboBox())
        self.list_button = button("Mở", "ghost", "sm")
        self.list_button.clicked.connect(lambda: self.open_list(self.list_box.currentText()))
        grid.addWidget(self.cell_label, 0, 0)
        grid.addLayout(cell_row, 0, 1)
        grid.addWidget(self.station_button, 0, 2)
        grid.addWidget(self.messages_label, 1, 1, 1, 2)
        grid.addWidget(label("Quy trình", "RowLabel"), 2, 0)
        grid.addWidget(self.list_box, 2, 1)
        grid.addWidget(self.list_button, 2, 2)
        work.addLayout(grid)
        warehouse = ros.processes.warehouse
        self.side_buttons[warehouse.last_side].setChecked(True)
        self.cell_number.setValue(warehouse.last_number)
        self.cell_number.valueChanged.connect(self._cell_changed)
        self.list_box.currentIndexChanged.connect(lambda _i: self._changed())
        layout.addWidget(self.work_card)

        # --- Tray -------------------------------------------------------------
        self.tray_card, tray = card("Khay")
        self.slot_grid = QGridLayout()
        self.slot_grid.setSpacing(6)
        tray.addLayout(self.slot_grid)
        self.slot_buttons = {}
        self.tray_hint = label("", "Muted", wrap=True)
        tray.addWidget(self.tray_hint)
        layout.addWidget(self.tray_card)

        # --- Speed ------------------------------------------------------------
        speed_card, speed = card("Tốc độ")
        self.speed_boxes, rows = {}, []
        for key, text, unit, step in SPEED_ROWS:
            low, high, _default = SPEED_LIMITS[key]
            box = QDoubleSpinBox()
            box.setRange(low, high)
            box.setDecimals(1)
            box.setSingleStep(step)
            box.setSuffix(f" {unit}")
            box.setKeyboardTracking(False)      # typing applies on Enter / focus-out
            box.setValue(SPEED_PRESETS[0][1][key])
            box.valueChanged.connect(lambda _v: self._show_effective_speed())
            self.speed_boxes[key] = box
            rows.append(speed_row(text, box, step))
        self.speed_presets = preset_row(panel, list(self.speed_boxes.values()), [
            (name, tuple(values[key] for key, *_ in SPEED_ROWS)) for name, values in SPEED_PRESETS])
        speed.addLayout(self.speed_presets)
        details = QWidget()
        detail_layout = QVBoxLayout(details)
        detail_layout.setContentsMargins(0, 0, 0, 0)
        for widget in rows:
            detail_layout.addWidget(widget)
        details.hide()
        self.speed_details = details
        speed.addWidget(details)
        line = QHBoxLayout()
        self.speed_label = label("", "Muted")
        line.addWidget(self.speed_label, 1)
        self.speed_detail_button = button("Chi tiết", "ghost", "sm")
        self.speed_detail_button.clicked.connect(self._toggle_speed_details)
        line.addWidget(self.speed_detail_button)
        speed.addLayout(line)
        layout.addWidget(speed_card)
        layout.addStretch(1)

        self.scroll = QScrollArea(self)
        self.scroll.setWidgetResizable(True)
        self.scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.scroll.setWidget(panel)
        outer.addWidget(self.scroll, 1)

        # --- Pinned footer -----------------------------------------------------
        self.footer = QFrame(self)
        self.footer.setObjectName("ActionFooter")
        foot = QVBoxLayout(self.footer)
        foot.setContentsMargins(14, 12, 14, 12)
        foot.setSpacing(6)
        self.start_button = button("", "success", "lg")
        self.start_button.setMinimumHeight(46)
        self.start_button.clicked.connect(lambda: self.start(now=self.kind() == "normal"))
        foot.addWidget(self.start_button)
        line = QHBoxLayout()
        self.now_button = button("Chạy ngay", "ghost", "sm",
                                 "Bỏ qua lệnh kho, cảm biến và MQTT.")
        self.now_button.clicked.connect(lambda: self.start(now=True))
        self.reset_button = button("RESET tác vụ", "ghost", "sm", "Xoá lỗi, về sẵn sàng.")
        self.reset_button.clicked.connect(lambda: self.ros.reset_task())
        line.addWidget(self.now_button, 1)
        line.addWidget(self.reset_button, 1)
        foot.addLayout(line)
        self.hint = label("", "Hint", wrap=True)
        self.hint.setAlignment(Qt.AlignCenter)
        foot.addWidget(self.hint)
        outer.addWidget(self.footer)

        self._show_effective_speed()
        self.refresh_lists()

    # ------------------------------------------------------------------ choices
    def kind(self):
        return next(key for key, btn in self.kind_buttons.items() if btn.isChecked())

    def speeds(self):
        return {key: round(float(box.value()), 1) for key, box in self.speed_boxes.items()}

    def joint_speed(self):
        return float(self.speed_boxes["joint_deg_s"].value())

    def _needs_cell(self):
        return self.kind() != "normal" and self.ros.processes.warehouse.mode == MODE_APP

    def cell_choice(self):
        side = next(key for key, btn in self.side_buttons.items() if btn.isChecked())
        return side, int(self.cell_number.value())

    def _cell_changed(self, *_):
        self._show_cell()
        self._changed()

    def _show_cell(self):
        """Cell name and the exact messages a run would send (the plan builds them again at start)."""
        processes = self.ros.processes
        warehouse, choice = processes.warehouse, self.cell_choice()
        try:
            self.cell_name.setText(warehouse.cell(*choice))
            start = " → ".join(payload for payload, _label in warehouse.fetch_messages(*choice))
            end = " → ".join(payload for payload, _label in warehouse.return_messages(*choice))
            text = f"Đầu: {start} · Xong: {end}"
        except ValueError as exc:
            self.cell_name.setText("—")
            text = str(exc)
        self.messages_label.setText(processes.warehouse_error or text)

    def refresh_lists(self, *_):
        """Lists of the chosen kind and the cell row, keeping the selection when possible."""
        processes, kind = self.ros.processes, self.kind()
        names = []
        for name in processes.names():
            process, _reason = processes.load(name)
            if process is None or process.kind == kind:     # a damaged file stays visible with its reason
                names.append(name)
        box = self.list_box
        if [box.itemText(i) for i in range(box.count())] != names:
            current = box.currentText()
            box.blockSignals(True)
            box.clear()
            box.addItems(names)
            box.setCurrentIndex(max(0, box.findText(current)) if names else -1)
            box.blockSignals(False)
        for widget in (self.cell_label, *self.side_buttons.values(), self.cell_number, self.cell_name,
                       self.station_button, self.messages_label):
            widget.setVisible(self._needs_cell())
        self._show_cell()
        self._changed()

    def select(self, name):
        """Show list ``name`` (after it was saved or opened in the editor)."""
        process, _reason = self.ros.processes.load(name)
        if process is not None:
            self.kind_buttons[process.kind].setChecked(True)
            self.refresh_lists()
            self.list_box.setCurrentText(name)

    def _changed(self):
        self._plan_key, self._refusal = None, ""
        self.render(self._status)

    def _current_plan(self):
        """``(plan, reason)`` of what the button would run, re-read once a second."""
        name, kind = self.list_box.currentText(), self.kind()
        dirty = bool(name) and self.is_dirty(name)
        key = (name, self.cell_choice(), kind, dirty, repr(self._status.get("cell")))
        now = time.monotonic()
        if key != self._plan_key or now - self._plan_at >= PLAN_RECHECK_SEC:
            self._plan_key, self._plan_at = key, now
            if not name:
                self._plan = (None, f"chưa có list loại {KINDS[kind]} (tạo ở tab Quy trình)")
            elif dirty:
                self._plan = (None, f"list “{name}” có thay đổi chưa lưu")
            else:
                # Readiness only: the warehouse cell is checked when the button is pressed.
                self._plan = self.ros.processes.prepare(name, now=True, speeds=self.speeds())
        return self._plan

    # ------------------------------------------------------------------ render
    def render(self, status):
        self._status = status = dict(status or {})
        plan, reason = self._current_plan()
        enabled, busy = bool(status.get("app_enabled")), process_is_busy(status)
        state = str(status.get("process_state", "IDLE")).upper()
        needs_reset = state in FAULT_STATES or state in STOPPING_STATES
        kind, name = self.kind(), self.list_box.currentText()
        cell = self.cell_name.text() if self._needs_cell() else ""

        camera = None
        if plan is not None and plan.calibrations:
            camera = self._camera_reason(plan, status)
        home = self.ros.processes.home_reason() if status else None
        self.readiness_panel.render(evaluate_readiness(
            status, home=home, list_reason="" if plan is not None else reason, camera=camera, mqtt=kind != "normal"))

        self.start_button.setText(f"CHẠY  {name}" if kind == "normal" else
                                  f"{KIND_VERB[kind]}   ô {cell}" if cell else KIND_VERB[kind])
        holding = bool((status.get("cell") or {}).get("holding"))
        free = enabled and not busy and not needs_reset and not holding and status.get("command_owner") is None
        self.start_button.setEnabled(free and plan is not None)
        self.now_button.setEnabled(free and plan is not None)
        self.start_button.setVisible(not needs_reset)
        self.now_button.setVisible(not needs_reset and kind != "normal")
        variant, size = ("reset", "lg") if needs_reset else ("ghost", "sm")
        if self.reset_button.property("variant") != variant:     # after a fault RESET takes the start button's place
            self.reset_button.setProperty("variant", variant)
            self.reset_button.setProperty("size", size)
            self.reset_button.setMinimumHeight(46 if needs_reset else 0)
            repolish(self.reset_button)
        self.work_card.setEnabled(not busy)

        if needs_reset:
            hint = FAULT_HELP
        elif not enabled:
            hint = "Bật ĐIỀU KHIỂN để bắt đầu."
        elif busy:
            hint = ""
        elif holding:
            hint = "Lấy vật ra rồi bấm “Gripper đã trống” ở cột bên trái."
        elif self._refusal:
            hint = f"Không chạy được: {self._refusal}"
        elif plan is None:
            hint = reason[:1].upper() + reason[1:]
        else:
            hint = ""
        self.hint.setText(hint)
        self.hint.setVisible(bool(hint))
        self._render_tray(status.get("cell") or {}, plan, busy)
        self._show_effective_speed()

    def _camera_reason(self, plan, status):
        if not self.ros.camera_pick_enabled:
            return "camera chưa bật"
        worker = self.ros.camera_pick_worker_info()
        if worker.get("state") != "ready":
            return f"camera: {worker.get('detail') or worker.get('state')}"
        for target, key, name in (("disc", "camera_pick_verified", "vật"), ("mold", "camera_mold_verified", "khuôn")):
            if target in plan.calibrations and status.get(key) is False:
                return f"hiệu chuẩn {name} chưa kiểm chứng (tab Camera gắp)"
        return ""

    def _render_tray(self, cell, plan, busy):
        slots = cell.get("slots") or {}
        if list(slots) != list(self.slot_buttons):
            for btn in self.slot_buttons.values():
                self.slot_grid.removeWidget(btn)
                btn.deleteLater()
            self.slot_buttons = {}
            for index, name in enumerate(slots):
                btn = button("", tooltip="Bấm để sửa trạng thái ô")
                btn.setObjectName("SlotButton")
                btn.clicked.connect(lambda _=False, n=name: self.change_slot(n))
                self.slot_grid.addWidget(btn, index // 3, index % 3)
                self.slot_buttons[name] = btn
        chosen = {} if plan is None else {slot: plan.steps[i - 1]["type"] for i, slot in plan.slots.items()}
        for name, btn in self.slot_buttons.items():
            value = slots[name]
            btn.setText(f"{name} · {SLOT_TEXT.get(value, value)}")
            btn.setEnabled(not busy)
            set_state(btn, "busy" if name in chosen else SLOT_STATE.get(value, "warn"))
        parts = [f"{'lấy từ' if kind == 'tray_take' else 'đặt vào'} {slot}" for slot, kind in chosen.items()]
        self.tray_hint.setText("Chưa dạy ô khay (tab Quy trình)." if not slots else
                               f"Lần chạy tới: {', '.join(parts)}" if parts else "Bấm vào ô để sửa trạng thái.")

    def _toggle_speed_details(self):
        show = self.speed_details.isHidden()
        self.speed_details.setVisible(show)
        self.speed_detail_button.setText("Thu gọn" if show else "Chi tiết")

    def _show_effective_speed(self):
        values = self.speeds()
        self.speed_label.setText(effective_speed_text(
            values["joint_deg_s"], values["linear_mm_s"], self._status.get("master_speed_pct")))

    # ------------------------------------------------------------------ commands
    def change_slot(self, name):
        """The application cannot see the tray: the operator says what is really in the slot."""
        box = QMessageBox(self)
        box.setWindowTitle(f"Ô {name}")
        box.setText(f"Nhìn khay: ô {name} đang thế nào?")
        empty = box.addButton("Trống", QMessageBox.AcceptRole)
        full = box.addButton("Có hàng", QMessageBox.AcceptRole)
        cancel = box.addButton("Hủy", QMessageBox.RejectRole)
        box.setDefaultButton(cancel)
        box.exec()
        state = {empty: EMPTY, full: FULL}.get(box.clickedButton())
        if state is not None:
            self._refuse(*self.ros.processes.set_slot_state(name, state))

    def _refuse(self, ok, reason):
        self._refusal = "" if ok else str(reason)
        self._plan_key = None
        self.render(self._status)
        return ok

    def start(self, now):
        name = self.list_box.currentText()
        cell = self.cell_choice() if self._needs_cell() and not now else None
        if name and self.is_dirty(name):
            return self._refuse(False, f"list “{name}” có thay đổi chưa lưu")
        processes = self.ros.processes
        plan, reason = processes.prepare(name, now=now, cell=cell, speeds=self.speeds())
        reason = reason if plan is None else processes.gate(plan)
        if reason:
            return self._refuse(False, reason)
        answer = QMessageBox.question(self, *self._confirmation(plan), QMessageBox.Yes | QMessageBox.No,
                                      QMessageBox.No)
        if answer != QMessageBox.Yes:
            self.log(f"Đã hủy {name}")
            return False
        return self._refuse(*processes.start(plan))

    @staticmethod
    def _confirmation(plan):
        verb = KIND_VERB[plan.process.kind]
        if plan.now:
            title = f"Chạy ngay “{plan.process.name}”?"
            how = "Robot chạy NGAY sau khi xác nhận."
            if plan.process.kind != "normal":
                how += "\nKhông gửi lệnh kho, không chờ cảm biến, không gửi CONVON."
        else:
            title = f"{verb} ô {plan.cell_name}?" if plan.cell_name else f"{verb}?"
            how = f"Robot tự chạy khi có CONVOFF (chờ ≤ {plan.wait_sec:.0f} s)."
            if plan.messages:
                names = {"export": "lấy khuôn", "RFID": "RFID", "import": "trả khuôn"}
                start = " rồi ".join(f"{p} ({names.get(label, label)})" for p, label in plan.messages)
                end = " rồi ".join(f"{p} ({names.get(label, label)})" for p, label in plan.returns)
                how += f"\nBắt đầu: app gửi {start}.\nXong việc: gửi {end}, rồi CONVON."
            else:
                how += "\nXác nhận xong rồi kho MỚI gửi lệnh."
        steps = "\n".join(f"  {i}. {text}" for i, text in enumerate(plan.titles, 1))
        speeds = plan.speeds
        return title, (f"{how}\nGripper sẽ MỞ ngay.\n\n"
                       f"List “{plan.process.name}”:\n{steps}\n\n"
                       f"{speeds['joint_deg_s']:g}°/s · {speeds['linear_mm_s']:g} mm/s · "
                       f"hạ {speeds['descent_mm_s']:g} mm/s\n\nChạy?")
