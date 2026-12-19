"""The steps of the running list, one row each (display only)."""

import time

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import QGridLayout, QProgressBar, QVBoxLayout, QWidget

from .progress import run_rows
from .theme import BORDER, button, label, set_state
from .widgets import ElidedLabel, StatusMark


def _time(seconds):
    return f"{int(seconds) // 60}:{int(seconds) % 60:02d}" if seconds >= 60 else f"{seconds:.0f} s"


class ProgressPanel(QWidget):
    cancel_wait = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)
        self._grid = QGridLayout()
        self._grid.setHorizontalSpacing(8)
        self._grid.setVerticalSpacing(2)
        self._grid.setColumnStretch(1, 1)
        layout.addLayout(self._grid)
        self.wait_bar = QProgressBar(self)
        self.wait_bar.setTextVisible(False)
        self.wait_bar.setFixedHeight(6)
        self.wait_bar.setStyleSheet(
            f"QProgressBar{{background:{BORDER};border:none;border-radius:3px;}}"
            "QProgressBar::chunk{background:#22d3ee;border-radius:3px;}")
        layout.addWidget(self.wait_bar)
        self.cancel_button = button("Hủy chờ", "stop", "sm")
        self.cancel_button.clicked.connect(self.cancel_wait)
        layout.addWidget(self.cancel_button)
        self._rows, self._states = [], []
        self.render({})

    def _row(self, index):
        while len(self._rows) <= index:
            line = 2 * len(self._rows)
            mark = StatusMark(parent=self)
            title, detail = ElidedLabel("", "StepTitle", self), ElidedLabel("", "StepDetail", self)
            duration = label("", "StepTime", self)
            duration.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            title.setMinimumHeight(18)
            detail.setMinimumHeight(16)
            self._grid.addWidget(mark, line, 0, Qt.AlignVCenter)
            self._grid.addWidget(title, line, 1)
            self._grid.addWidget(duration, line, 2)
            self._grid.addWidget(detail, line + 1, 1, 1, 2)
            self._rows.append((mark, title, detail, duration))
        return self._rows[index]

    def render(self, status, now=None):
        rows = run_rows(status, time.time() if now is None else now)
        waiting = None
        for index, row in enumerate(rows):
            mark, title, detail, duration = self._row(index)
            mark.set_state(row.state)
            title.set_full_text(row.title)
            set_state(title, row.state)
            detail.set_full_text(row.detail)
            text = "" if row.seconds is None else _time(row.seconds)
            if row.wait_sec:
                waiting = row
                text = f"{_time(row.seconds)} / {_time(row.wait_sec)}"
            duration.setText(text)
            for widget in (mark, title, duration):
                widget.show()
            detail.setVisible(bool(row.detail))
        for widgets in self._rows[len(rows):]:
            for widget in widgets:
                widget.hide()
        self.wait_bar.setVisible(waiting is not None)
        self.cancel_button.setVisible(waiting is not None)
        if waiting is not None:
            self.wait_bar.setRange(0, int(waiting.wait_sec))
            self.wait_bar.setValue(min(int(waiting.seconds), int(waiting.wait_sec)))
        self._states = [row.state for row in rows]

    def row_states(self):
        return list(self._states)
