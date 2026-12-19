"""History tab: recent cycles recorded by the telemetry recorder.

Read-only presentation. Data comes from ``ros.cycle_history(limit)``; this
module never parses telemetry files itself and never commands the robot.
"""

import os
import re
import time

from PySide6.QtCore import Qt
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (
    QAbstractItemView,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from .theme import STATE_COLORS, button, card, label

STATUS_TEXT = {
    "completed": ("Hoàn tất", "ok"),
    "failed": ("Lỗi", "bad"),
    "aborted": ("Đã dừng", "warn"),
    "incomplete": ("Đang chạy", "busy"),
}
DIRECTION_TEXT = {"A_TO_B": "A → B", "B_TO_A": "B → A", "EXPORT": "Xuất", "IMPORT": "Nhập", "PROCESS": "Khác",
                  "CAMERA_PICK": "Camera", "CAMERA_MOLD": "Thử khuôn"}
MODE_TEXT = {"manual": "Chạy ngay", "mqtt": "MQTT"}
COLUMNS = ("Lúc", "Chiều", "Chế độ", "Kết quả", "Giây", "Bước lỗi")


def short_path(path):
    """Show paths under the home directory as ``~/...``."""
    text = str(path)
    home = os.path.expanduser("~")
    return "~" + text[len(home):] if text == home or text.startswith(home + os.sep) else text


def failed_step_tooltip(row):
    """Raw failed step code and backend reason, each only when present."""
    parts = (row.get("failed_step"), row.get("reason"))
    return "\n".join(str(part) for part in parts if part)


def failed_step_text(step):
    """ "Bước 3" for a step of a list (QT_3_...) or of an old A/B cycle (STEP_3_...)."""
    match = re.match(r"^(QT|STEP)_(\d+)_", str(step or "").upper())
    if match:
        return f"Bước {match.group(2)}" + ("/5" if match.group(1) == "STEP" else "")
    if str(step or "").upper().startswith("PREFLIGHT"):
        return "Preflight"
    return str(step or "")


def summarize_rows(rows):
    """Small pure helper used by the header numbers (tested without Qt)."""
    finished = [r for r in rows if r.get("status") != "incomplete"]
    completed = [r for r in finished if r.get("status") == "completed"]
    durations = [float(r["duration_s"]) for r in completed if r.get("duration_s") is not None]
    return {
        "count": len(finished),
        "success_pct": (100.0 * len(completed) / len(finished)) if finished else None,
        "mean_cycle_s": (sum(durations) / len(durations)) if durations else None,
    }


class HistoryPanel(QWidget):
    LIMIT = 50

    def __init__(self, ros, parent=None):
        super().__init__(parent)
        self.ros = ros
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)

        summary_card, summary = card("50 chu trình gần nhất")
        grid = QGridLayout()
        grid.setHorizontalSpacing(12)
        self.count_value = label("—", "BigValue")
        self.success_value = label("—", "BigValue")
        self.mean_value = label("—", "BigValue")
        for column, (title, value) in enumerate(
            (("Chu trình", self.count_value), ("Thành công", self.success_value), ("Trung bình", self.mean_value))
        ):
            grid.addWidget(label(title, "Muted"), 0, column)
            grid.addWidget(value, 1, column)
        summary.addLayout(grid)
        layout.addWidget(summary_card)

        table_card, table_layout = card(None)
        top = QHBoxLayout()
        top.addWidget(label("LỊCH SỬ", "CardTitle"))
        self.refresh_button = button("Làm mới", "ghost", "sm")
        self.refresh_button.clicked.connect(self.refresh)
        top.addStretch(1)
        top.addWidget(self.refresh_button)
        table_layout.addLayout(top)

        self.table = QTableWidget(0, len(COLUMNS))
        self.table.setHorizontalHeaderLabels(COLUMNS)
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setAlternatingRowColors(True)
        self.table.setWordWrap(False)
        self.table.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.table.setTextElideMode(Qt.ElideRight)
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(QHeaderView.ResizeToContents)
        header.setSectionResizeMode(len(COLUMNS) - 1, QHeaderView.Stretch)
        self.table.setMinimumHeight(260)
        table_layout.addWidget(self.table)

        directory = getattr(self.ros, "telemetry_directory", lambda: None)()
        self.path_label = label(
            f"Dữ liệu đo: {short_path(directory)}" if directory else "Chưa bật ghi lịch sử.",
            "Hint",
            wrap=True,
        )
        # Off screen: the same text is the refresh button's tooltip (only "telemetry is off" stays visible).
        table_layout.addWidget(self.path_label)
        self.path_label.setVisible(not directory)
        self.refresh_button.setToolTip(self.path_label.text() + "\nPhân tích đầy đủ: scripts/analyze_telemetry.py")
        layout.addWidget(table_card)
        layout.addStretch(1)

    # ------------------------------------------------------------------
    def refresh(self):
        getter = getattr(self.ros, "cycle_history", None)
        rows = getter(self.LIMIT) if callable(getter) else []
        numbers = summarize_rows(rows)
        self.count_value.setText(str(numbers["count"]))
        self.success_value.setText(
            "—" if numbers["success_pct"] is None else f"{numbers['success_pct']:.0f} %"
        )
        self.mean_value.setText("—" if numbers["mean_cycle_s"] is None else f"{numbers['mean_cycle_s']:.1f} s")

        self.table.setRowCount(len(rows))
        for index, row in enumerate(rows):
            started = row.get("start_time")
            when = time.strftime("%H:%M:%S", time.localtime(started)) if started else "—"
            when_full = time.strftime("%d/%m/%Y %H:%M:%S", time.localtime(started)) if started else ""
            status_text, state = STATUS_TEXT.get(row.get("status"), (str(row.get("status")), "idle"))
            duration = row.get("duration_s")
            values = (
                when,
                DIRECTION_TEXT.get(row.get("direction"), row.get("direction", "")),
                MODE_TEXT.get(row.get("mode"), row.get("mode", "")),
                status_text,
                "—" if duration is None else f"{float(duration):.1f}",
                failed_step_text(row.get("failed_step", "")),
            )
            for column, value in enumerate(values):
                item = QTableWidgetItem(str(value))
                if column == 0 and when_full:
                    item.setToolTip(when_full)
                if column == 3:
                    item.setForeground(QColor(STATE_COLORS[state][0]))
                if column == 5:
                    item.setToolTip(failed_step_tooltip(row))
                self.table.setItem(index, column, item)
