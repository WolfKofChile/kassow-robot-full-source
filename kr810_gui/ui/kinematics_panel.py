"""Kinematics tab: the KR810 standard DH table and observer-only pose capture.

The DH table is a read-only presentation of the nominal model geometry. The
pose-capture card (option A, S2 input) only *reads* joints and controller TCP
through the application's getters while the operator holds the robot still
after moving it with the Teach Pendant; it never commands the robot.
"""

import math
import time

import numpy as np
from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QAbstractItemView,
    QHeaderView,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from ..kinematics import dh_forward, default_model_path, load_kr810_chain, standard_dh
from ..kinematics.validation import MIN_POSES
from ..settings.runtime import MQTT_FLOW_CONFIG_PATH, PHASE1_POINTS_PATH, POSE_CAPTURE_DIR, TELEMETRY_DIR
from ..telemetry.pose_capture import PoseCaptureError, PoseCaptureFile, PoseSampler, read_snapshot
from .theme import TOOL_COLUMN_PX, button, card, label

COLUMNS = ("Khớp", "θ₀ [°]", "d [mm]", "a [mm]", "α [°]", "Giới hạn [°]")
CHECK_CONFIGURATIONS = 100
TAB_WIDTH_PX = TOOL_COLUMN_PX

NOTES = ("DH danh nghĩa, chưa hiệu chuẩn; mặt bích = khung 7, chưa gồm dụng cụ.",)

CAPTURE_TICK_MS = 50
CAPTURE_HINT = "Jog bằng Teach Pendant, để robot đứng yên rồi bấm Ghi tư thế (~10 tư thế)."


def _angle_text(degrees):
    value = (degrees + 180.0) % 360.0 - 180.0
    if math.isclose(value, -180.0, abs_tol=1e-9):
        value = 180.0
    return f"{round(value, 3) + 0.0:.3f}"


def _length_text(mm):
    return f"{round(mm, 3) + 0.0:.3f}"


def dh_table_rows(rows, chain):
    """Display strings per joint (pure; tested without Qt)."""
    lower, upper = np.degrees(chain.lower_limits), np.degrees(chain.upper_limits)
    return [
        (
            str(row.index),
            _angle_text(row.theta_offset_deg),
            _length_text(row.d_mm),
            _length_text(row.a_mm),
            _angle_text(row.alpha_deg),
            f"{lower[i]:.0f} … {upper[i]:.0f}",
        )
        for i, row in enumerate(rows)
    ]


def verify_dh(chain, rows, tool, count=CHECK_CONFIGURATIONS):
    """Largest flange-position difference (mm) between DH and model FK."""
    rng = np.random.default_rng(810)
    lower = np.maximum(chain.lower_limits, -math.pi)
    upper = np.minimum(chain.upper_limits, math.pi)
    worst = 0.0
    for _ in range(count):
        q = rng.uniform(lower, upper)
        difference = chain.forward(q)[:3, 3] - dh_forward(rows, q, tool)[:3, 3]
        worst = max(worst, float(np.linalg.norm(difference)) * 1000.0)
    return worst


class KinematicsPanel(QWidget):
    def __init__(self, model_path=None, parent=None, *, ros=None, capture_dir=None, clock=None):
        super().__init__(parent)
        self._ros = ros
        self._capture_dir = capture_dir
        self._clock = clock or time.monotonic
        self._capture_file = None
        self._sampler = None
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)

        table_card, table_layout = card("Bảng DH")
        self.table = QTableWidget(0, len(COLUMNS))
        self.table.setHorizontalHeaderLabels(COLUMNS)
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setAlternatingRowColors(True)
        self.table.setWordWrap(False)
        self.table.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(QHeaderView.ResizeToContents)
        header.setSectionResizeMode(len(COLUMNS) - 1, QHeaderView.Stretch)
        self.table.setMinimumHeight(250)
        table_layout.addWidget(self.table)

        self.status_label = label("", "Muted", wrap=True)
        table_layout.addWidget(self.status_label)
        layout.addWidget(table_card)

        self.note_labels = [label(text, "Hint", self) for text in NOTES]   # shown as the table's tooltip
        for note in self.note_labels:
            note.hide()
        self.table.setToolTip("\n".join(NOTES))

        capture_card, capture_layout = card("Ghi tư thế")
        self.capture_hint_label = label(CAPTURE_HINT, "Hint", self)   # shown as the button's tooltip
        self.capture_hint_label.hide()
        self.capture_button = button("Ghi tư thế", "primary")
        self.capture_button.clicked.connect(self.start_capture)
        self.capture_button.setToolTip(CAPTURE_HINT)
        capture_layout.addWidget(self.capture_button)
        self.capture_status_label = label("", "Muted", wrap=True)
        self.capture_status_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        capture_layout.addWidget(self.capture_status_label)
        self.capture_count_label = label("", "Muted", wrap=True)
        capture_layout.addWidget(self.capture_count_label)
        layout.addWidget(capture_card)
        layout.addStretch(1)

        self._capture_timer = QTimer(self)
        self._capture_timer.setInterval(CAPTURE_TICK_MS)
        self._capture_timer.timeout.connect(self.capture_tick)
        if ros is None:
            self.capture_button.setEnabled(False)
            self.capture_status_label.setText("Không có kết nối robot - chỉ hiển thị bảng DH.")
        self._update_count()

        self._load(model_path or default_model_path())

    def _load(self, model_path):
        try:
            chain = load_kr810_chain(model_path)
            rows, tool = standard_dh(chain)
            worst_mm = verify_dh(chain, rows, tool)
        except Exception as exc:  # presentation only: report, never raise into the GUI
            self.table.setRowCount(0)
            self.status_label.setText(f"Không đọc được mô hình robot: {model_path} ({type(exc).__name__}: {exc})")
            self.status_label.show()
            return
        table_rows = dh_table_rows(rows, chain)
        self.table.setRowCount(len(table_rows))
        for r, values in enumerate(table_rows):
            for c, value in enumerate(values):
                item = QTableWidgetItem(value)
                item.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter if c else Qt.AlignCenter)
                self.table.setItem(r, c, item)
        self.status_label.setText("")             # the FK self-check stays in the table's tooltip
        self.status_label.hide()
        self.table.setToolTip("\n".join(NOTES + (f"FK khớp mô hình (≤ {worst_mm:.0e} mm)",)))

    def notes_text(self):
        return "\n".join(note.text() for note in self.note_labels)

    def status_text(self):
        return self.status_label.text()

    # ------------------------------------------------------------------
    # Pose capture (observer only)
    # ------------------------------------------------------------------
    @property
    def capture_active(self):
        return self._sampler is not None

    @property
    def capture_count(self):
        return self._capture_file.count if self._capture_file is not None else 0

    def capture_hint_text(self):
        return self.capture_hint_label.text()

    def capture_status_text(self):
        return self.capture_status_label.text()

    def start_capture(self):
        if self._ros is None or self.capture_active:
            return
        self._sampler = PoseSampler()
        self.capture_button.setEnabled(False)
        self.capture_status_label.setText("Đang lấy mẫu... giữ robot đứng yên.")
        self._capture_timer.start()

    def capture_tick(self):
        """One sampling step (QTimer-driven; tests call it with a fake clock)."""
        if not self.capture_active:
            return
        try:
            self._sampler.add(*read_snapshot(self._ros), self._clock())
            pose = self._sampler.result()
            if pose is None:
                return
            capture = self._ensure_capture_file()
            path = capture.append(pose)
        except PoseCaptureError as exc:
            self._finish_capture(f"Chưa ghi: {exc}.")
            return
        self._finish_capture(
            f"Đã ghi tư thế {capture.count} ({pose['n']} mẫu trong {pose['duration']:.2f} s, "
            f"dao động {pose['spread_deg']:.3f}°) vào: {path}"
        )

    def _ensure_capture_file(self):
        if self._capture_file is None:
            self._capture_file = PoseCaptureFile(
                self._capture_dir or POSE_CAPTURE_DIR,
                backend=getattr(self._ros, "backend_name", ""),
                forbidden_files=(PHASE1_POINTS_PATH, MQTT_FLOW_CONFIG_PATH),
                forbidden_dirs=(TELEMETRY_DIR,),
            )
        return self._capture_file

    def _finish_capture(self, message):
        self._capture_timer.stop()
        self._sampler = None
        self.capture_button.setEnabled(True)
        self.capture_status_label.setText(message)
        self._update_count()

    def _update_count(self):
        self.capture_count_label.setText(
            f"Đã ghi {self.capture_count} / 10 (tối thiểu {MIN_POSES})"
        )
