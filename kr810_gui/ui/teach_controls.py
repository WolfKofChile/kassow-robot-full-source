"""Teach-point controls for A/A'/B/B' without persistence implementation.

The dialog only captures/edits values; the parent window owns persistence via
``parent.load_phase1_points()`` and ``parent.save_phase1_points(...)``.
"""

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QAbstractSpinBox,
    QApplication,
    QDialog,
    QDoubleSpinBox,
    QGridLayout,
    QHBoxLayout,
    QMessageBox,
    QSlider,
    QVBoxLayout,
)

from .theme import button, card, label, set_state


POINT_INFO = {
    "A": ("A", "Trạm A — vị trí gắp/thả chính xác"),
    "AP": ("A'", "Điểm tiếp cận — thẳng phía trên A"),
    "B": ("B", "Trạm B — vị trí gắp/thả chính xác"),
    "BP": ("B'", "Điểm tiếp cận — thẳng phía trên B"),
}
DISPLAY_ORDER = ("A", "AP", "B", "BP")


class CustomMotionDialog(QDialog):
    """Teach four reusable station poses for bidirectional hybrid motion.

    A' and B' are explicit taught joint configurations because long-distance
    transfer is performed with MoveJoint. A and B retain TCP poses because the
    local approach/retract segments are performed with MoveLinear. Either A or
    B can be the PICK station depending on the selected direction.
    """

    POINT_ORDER = ("AP", "A", "BP", "B")

    def __init__(self, ros, parent=None):
        super().__init__(parent)
        self.ros = ros
        self._programmatic_update = False
        self._mode_initialized = False

        self.point_a_prime_ready = False
        self.point_a_ready = False
        self.point_b_prime_ready = False
        self.point_b_ready = False
        self.point_a_prime_tcp = None
        self.point_a_tcp = None
        self.point_b_prime_tcp = None
        self.point_b_tcp = None

        self.setWindowTitle("Dạy điểm — A · A' · B · B'")
        self.setModal(False)

        outer = QVBoxLayout(self)
        outer.setContentsMargins(16, 14, 16, 14)
        outer.setSpacing(12)

        # --- How-to -----------------------------------------------------------
        guide_card, guide = card("Cách dạy điểm")
        steps = QHBoxLayout()
        steps.setSpacing(16)
        for number, text in (
            ("1", "Đưa robot tới đúng vị trí trạm A (Teach Pendant / Jog) → nhấn Lưu ở cột A."),
            ("2", "Nâng thẳng lên ≥ 10 mm, giữ nguyên hướng tool → nhấn Lưu ở cột A'."),
            ("3", "Làm tương tự cho B và B'. Điểm được lưu tự động."),
        ):
            column = QHBoxLayout()
            column.setSpacing(8)
            badge = label(number, "Chip")
            set_state(badge, "busy")
            badge.setFixedWidth(28)
            column.addWidget(badge, 0, Qt.AlignTop)
            column.addWidget(label(text, "Muted", wrap=True), 1)
            steps.addLayout(column, 1)
        guide.addLayout(steps)
        outer.addWidget(guide_card)

        # --- Point columns ------------------------------------------------------
        self.status_labels = {}
        self.pointAP = []
        self.pointA = []
        self.pointBP = []
        self.pointB = []
        lists = {"AP": self.pointAP, "A": self.pointA, "BP": self.pointBP, "B": self.pointB}
        capture = {"AP": self.getAP, "A": self.getA, "BP": self.getBP, "B": self.getB}
        test = {"AP": self.moveAP, "BP": self.moveBP}

        columns = QHBoxLayout()
        columns.setSpacing(10)
        for key in DISPLAY_ORDER:
            name, role = POINT_INFO[key]
            point_card, point_layout = card(None, spacing=6)
            title = label(name, "AppTitle")
            point_layout.addWidget(title)
            point_layout.addWidget(label(role, "Hint", wrap=True))
            badge = label("chưa có", "Badge")
            badge.setAlignment(Qt.AlignCenter)
            set_state(badge, "warn")
            self.status_labels[key] = badge
            point_layout.addWidget(badge)

            grid = QGridLayout()
            grid.setHorizontalSpacing(6)
            grid.setVerticalSpacing(3)
            for i in range(7):
                grid.addWidget(label(f"J{i + 1}", "JointName"), i, 0)
                box = self._new_joint_box(key)
                lists[key].append(box)
                grid.addWidget(box, i, 1)
            grid.setColumnStretch(1, 1)
            point_layout.addLayout(grid)

            save_btn = button(f"Lưu vị trí hiện tại → {name}", "primary")
            save_btn.clicked.connect(capture[key])
            point_layout.addWidget(save_btn)
            if key in test:
                test_btn = button(f"Chạy thử tới {name}", "ghost", "sm")
                test_btn.setToolTip(f"MoveJoint tới {name} với tốc độ bên dưới (cần ĐIỀU KHIỂN bật).")
                test_btn.clicked.connect(test[key])
                point_layout.addWidget(test_btn)
            else:
                point_layout.addWidget(
                    label(f"{name} chỉ được tới bằng MoveLinear từ {name}'.", "Hint", wrap=True)
                )
            columns.addWidget(point_card, 1)
        outer.addLayout(columns)

        # --- Speed + footer -------------------------------------------------
        footer_card, footer = card(None)
        row = QHBoxLayout()
        row.addWidget(label("Tốc độ chạy thử (MoveJoint)", "Muted"))
        self.speed = QSlider(Qt.Horizontal)
        self.speed.setRange(1, 30)
        self.speed.setValue(int(round(self.parent().get_speed())))
        self.speed.valueChanged.connect(self.update_speed)
        row.addWidget(self.speed, 1)
        self.speedValue = label(f"{self.speed.value()} deg/s", "Value")
        self.speedValue.setFixedWidth(80)
        self.speedValue.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        row.addWidget(self.speedValue)
        close_btn = button("Đóng", "ghost")
        close_btn.clicked.connect(self.hide)
        row.addSpacing(12)
        row.addWidget(close_btn)
        footer.addLayout(row)
        footer.addWidget(
            label(
                "Sửa tay một giá trị khớp sẽ xóa tư thế TCP đã lưu của điểm đó — "
                "cần nhấn Lưu lại để điểm sẵn sàng.",
                "Hint",
                wrap=True,
            )
        )
        outer.addWidget(footer_card)

        self._load_saved_phase1_points()
        self._mode_initialized = True
        self._fit_to_screen()

    def _fit_to_screen(self):
        screen = self.screen() or QApplication.primaryScreen()
        if screen is None:
            self.resize(1000, 640)
            return
        area = screen.availableGeometry()
        width = min(1080, max(860, area.width() - 40))
        height = min(680, max(560, area.height() - 40))
        self.resize(width, height)
        self.move(
            area.x() + max(0, (area.width() - width) // 2),
            area.y() + max(0, (area.height() - height) // 2),
        )

    def showEvent(self, event):
        self._fit_to_screen()
        super().showEvent(event)

    @staticmethod
    def _point_title(key):
        return {"AP": "A' (tiếp cận)", "A": "A (trạm)", "BP": "B' (tiếp cận)", "B": "B (trạm)"}[key]

    def _new_joint_box(self, key):
        box = QDoubleSpinBox()
        box.setDecimals(2)
        box.setRange(-360.0, 360.0)
        box.setSingleStep(1.0)
        box.setSuffix("°")
        box.setAlignment(Qt.AlignRight)
        box.setButtonSymbols(QAbstractSpinBox.ButtonSymbols.NoButtons)
        box.setKeyboardTracking(False)
        box.setMinimumWidth(90)
        box.valueChanged.connect(lambda _v, k=key: self._mark_ready(k))
        return box

    def _set_ready_badge(self, key, ready=True):
        badge = self.status_labels[key]
        badge.setText("✓ sẵn sàng" if ready else "chưa có")
        set_state(badge, "ok" if ready else "warn")

    def _state_attrs(self, key):
        return {
            "AP": ("point_a_prime_ready", "point_a_prime_tcp", self.pointAP),
            "A": ("point_a_ready", "point_a_tcp", self.pointA),
            "BP": ("point_b_prime_ready", "point_b_prime_tcp", self.pointBP),
            "B": ("point_b_ready", "point_b_tcp", self.pointB),
        }[key]

    def _mark_ready(self, key):
        if self._programmatic_update:
            return
        ready_attr, tcp_attr, _boxes = self._state_attrs(key)
        setattr(self, ready_attr, True)
        # A manually edited joint target no longer has a trustworthy TCP pose.
        setattr(self, tcp_attr, None)
        self._set_ready_badge(key, False)
        self._persist_points()

    def _capture(self, key):
        if not self.ros.has_fresh_state():
            QMessageBox.warning(self, "Trạng thái robot", "Chưa có trạng thái robot mới. Không thể lưu điểm an toàn.")
            return
        joints = self.ros.get_current_joint()
        tcp = self.ros.get_current_tcp_pose()
        if tcp is None or len(tcp.get("pos", [])) != 3 or len(tcp.get("rot", [])) != 3:
            QMessageBox.warning(self, "Tư thế TCP", "Chưa đọc được tư thế TCP hiện tại. Không thể lưu điểm này.")
            return
        tcp = {"pos": [float(v) for v in tcp["pos"]], "rot": [float(v) for v in tcp["rot"]]}
        ready_attr, tcp_attr, boxes = self._state_attrs(key)
        self._programmatic_update = True
        try:
            for i in range(7):
                boxes[i].setValue(float(joints[i]))
        finally:
            self._programmatic_update = False
        setattr(self, ready_attr, True)
        setattr(self, tcp_attr, tcp)
        self._set_ready_badge(key, True)
        self._persist_points()
        p = tcp["pos"]
        self.parent().add_log(
            f"Đã lưu {self._point_title(key)}: TCP X={p[0]:.1f} Y={p[1]:.1f} Z={p[2]:.1f} mm"
        )

    def _load_saved_phase1_points(self):
        parent = self.parent()
        if parent is None or not hasattr(parent, "load_phase1_points"):
            return
        data = parent.load_phase1_points()
        mappings = {
            "AP": ("point_a_prime", "point_a_prime_tcp", "point_a_prime_ready"),
            "A": ("point_a", "point_a_tcp", "point_a_ready"),
            "BP": ("point_b_prime", "point_b_prime_tcp", "point_b_prime_ready"),
            "B": ("point_b", "point_b_tcp", "point_b_ready"),
        }
        self._programmatic_update = True
        try:
            for key, (joint_key, tcp_key, ready_key) in mappings.items():
                joints = data.get(joint_key)
                tcp = data.get(tcp_key)
                ready_attr, tcp_attr, boxes = self._state_attrs(key)
                if isinstance(joints, list) and len(joints) == 7:
                    for box, value in zip(boxes, joints):
                        box.setValue(float(value))
                    setattr(self, ready_attr, bool(data.get(ready_key, True)))
                if isinstance(tcp, dict) and len(tcp.get("pos", [])) == 3 and len(tcp.get("rot", [])) == 3:
                    setattr(self, tcp_attr, {
                        "pos": [float(v) for v in tcp["pos"]],
                        "rot": [float(v) for v in tcp["rot"]],
                    })
                actual_ready = bool(getattr(self, ready_attr)) and getattr(self, tcp_attr) is not None
                setattr(self, ready_attr, actual_ready)
                self._set_ready_badge(key, actual_ready)
            speed = data.get("speed_deg_s")
            if speed is not None:
                self.speed.setValue(int(round(float(speed))))
        finally:
            self._programmatic_update = False

        if any((self.point_a_ready, self.point_b_ready)) and not (self.point_a_prime_ready and self.point_b_prime_ready):
            parent.add_log("Điểm A/B được khôi phục nhưng còn thiếu A'/B'. Hãy dạy A' và B'.")
        elif all((self.point_a_prime_ready, self.point_a_ready, self.point_b_prime_ready, self.point_b_ready)):
            parent.add_log("Đã khôi phục đủ 4 điểm A' · A · B' · B (khớp + TCP)")
        if hasattr(parent, "_refresh_phase1_ready_label"):
            parent._refresh_phase1_ready_label()

    def _persist_points(self):
        parent = self.parent()
        if parent is None or not hasattr(parent, "save_phase1_points"):
            return
        parent.save_phase1_points(
            point_a_prime=self.get_point_a_prime(),
            point_a=self.get_point_a(),
            point_b_prime=self.get_point_b_prime(),
            point_b=self.get_point_b(),
            speed=self.speed.value(),
            ready_a_prime=self.point_a_prime_ready,
            ready_a=self.point_a_ready,
            ready_b_prime=self.point_b_prime_ready,
            ready_b=self.point_b_ready,
            point_a_prime_tcp=self.point_a_prime_tcp,
            point_a_tcp=self.point_a_tcp,
            point_b_prime_tcp=self.point_b_prime_tcp,
            point_b_tcp=self.point_b_tcp,
        )
        if hasattr(parent, "_refresh_phase1_ready_label"):
            parent._refresh_phase1_ready_label()

    def getAP(self): self._capture("AP")
    def getA(self): self._capture("A")
    def getBP(self): self._capture("BP")
    def getB(self): self._capture("B")

    @staticmethod
    def _values(boxes):
        return [box.value() for box in boxes]

    def get_point_a_prime(self): return self._values(self.pointAP)
    def get_point_a(self): return self._values(self.pointA)
    def get_point_b_prime(self): return self._values(self.pointBP)
    def get_point_b(self): return self._values(self.pointB)

    def _test_move(self, key, joints, ready):
        if not ready:
            QMessageBox.warning(self, self._point_title(key), f"Hãy lưu {self._point_title(key)} trước.")
            return
        self.ros.move_point(joints, self.speed.value(), f"Test MoveJoint {self._point_title(key)}")

    def moveAP(self): self._test_move("AP", self.get_point_a_prime(), self.point_a_prime_ready)
    def moveA(self):
        QMessageBox.information(self, "Quy tắc di chuyển", "Điểm A chỉ được tới bằng MoveLinear từ A'.")
    def moveBP(self): self._test_move("BP", self.get_point_b_prime(), self.point_b_prime_ready)
    def moveB(self):
        QMessageBox.information(self, "Quy tắc di chuyển", "Điểm B chỉ được tới bằng MoveLinear từ B'.")

    def get_speed(self):
        return self.speed.value()

    def update_speed(self, value):
        self.speedValue.setText(f"{value} deg/s")
        self.parent().set_speed(value)
        if self._mode_initialized:
            self._persist_points()
