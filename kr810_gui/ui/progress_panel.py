"""Vertical stepper for preflight + the five pick/place steps (display only)."""

import time

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QGridLayout, QWidget

from .progress import StepClock, cycle_progress, step_index
from .theme import label, set_state
from .widgets import ElidedLabel, StatusMark

TERMINAL = {"DONE", "ERROR", "ABORTED"}


class ProgressPanel(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self._grid = QGridLayout(self)
        self._grid.setContentsMargins(0, 0, 0, 0)
        self._grid.setHorizontalSpacing(8)
        self._grid.setVerticalSpacing(3)
        self._grid.setColumnStretch(1, 1)
        self._rows = []
        for index in range(7):  # preflight + 5 steps + optional MQTT completion
            mark = StatusMark(parent=self)
            title = label("", "StepTitle", self)
            detail = ElidedLabel("", "StepDetail", self)
            duration = label("", "StepTime", self)
            duration.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            title.setMinimumHeight(18)
            detail.setMinimumHeight(16)
            row = index * 2
            self._grid.addWidget(mark, row, 0, Qt.AlignVCenter)
            self._grid.addWidget(title, row, 1)
            self._grid.addWidget(duration, row, 2)
            self._grid.addWidget(detail, row + 1, 1, 1, 2)
            if index:
                self._grid.setRowMinimumHeight(row - 1, 18)
            self._rows.append((mark, title, detail, duration))
        self._clock = StepClock()
        self._last_index = None
        self._states = []
        self._mqtt_cycle = False
        self.render({})

    @property
    def mqtt_cycle(self):
        """True while the displayed cycle belongs to the MQTT workflow."""
        return self._mqtt_cycle

    def _latch_mqtt_cycle(self, status, state):
        # mqtt_flow_process / last_event survive the job; only mqtt_flow_active
        # (WAIT_TRIGGER / ROBOT_TASK) tells that the current cycle is an MQTT one.
        if status.get("mqtt_flow_active"):
            self._mqtt_cycle = True
        elif state in ("IDLE", "STARTING"):
            self._mqtt_cycle = False

    def render(self, status, direction_hint="A_TO_B", now=None):
        status = status or {}
        now = time.monotonic() if now is None else now
        state = str(status.get("process_state") or "IDLE").upper()
        self._latch_mqtt_cycle(status, state)
        index = step_index(state)
        if index is not None:
            self._last_index = index
            self._clock.update(index, now)
        elif state in TERMINAL or state == "IDLE":
            self._clock.stop(now)
        rows = cycle_progress(status, direction_hint, self._last_index, self._mqtt_cycle)
        if state == "IDLE":
            self._last_index = None
        durations = self._clock.durations(now)
        self._states = []
        for position, widgets in enumerate(self._rows):
            for widget in widgets:
                widget.setVisible(position < len(rows))
        for row, (mark, title, detail, duration) in zip(rows, self._rows):
            mark.set_state(row.state)
            title.setText(f"{row.index}. {row.title}" if 1 <= row.index <= 5 else row.title)
            set_state(title, row.state)
            detail.set_full_text(row.detail)
            seconds = durations.get(row.index) if row.state != "pending" else None
            duration.setText("" if seconds is None else f"{seconds:.1f} s")
            self._states.append(row.state)

    def row_states(self):
        return list(self._states)
