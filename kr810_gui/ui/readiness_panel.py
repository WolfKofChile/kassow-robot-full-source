"""The "Điều kiện chạy" card: renders rows produced by :mod:`readiness`.

Presentation only; it never calls the backend and never enables a button.
"""

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QGridLayout, QHBoxLayout

from .readiness import summarize
from .theme import button, card, label, set_state
from .widgets import ElidedLabel, StatusMark


class ReadinessPanel:
    TITLE = "Điều kiện chạy"
    FOOTNOTE = "Chỉ là điều kiện phần mềm. Luôn quan sát trạm và giữ E-STOP trong tầm tay."

    def __init__(self, parent=None):
        self.frame, layout = card(self.TITLE, parent, spacing=6)
        self.summary = label("Chưa đủ dữ liệu để đánh giá", "Banner", parent, wrap=True)
        set_state(self.summary, "idle")
        summary_row = QHBoxLayout()
        summary_row.setSpacing(6)
        summary_row.addWidget(self.summary, 1)
        self.details_button = button("Chi tiết", "ghost", "sm", parent=parent)
        self.details_button.setToolTip("Hiện / ẩn từng điều kiện")
        self.details_button.clicked.connect(self._toggle_details)
        summary_row.addWidget(self.details_button)
        layout.addLayout(summary_row)
        # Rows collapse only while every evaluated row passes; any problem expands them.
        self._operator_expanded = False
        self._rows_hidden = False
        self._grid = QGridLayout()
        self._grid.setHorizontalSpacing(8)
        self._grid.setVerticalSpacing(5)
        self._grid.setColumnStretch(1, 1)
        layout.addLayout(self._grid)
        layout.addWidget(label(self.FOOTNOTE, "Caption", parent, wrap=True))
        self._rows = {}
        self._parent = parent

    def _row(self, key):
        if key not in self._rows:
            index = len(self._rows)
            mark = StatusMark(parent=self._parent)
            name = label("", "RowLabel", self._parent)
            detail = ElidedLabel("", "RowDetail", self._parent)
            detail.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            self._grid.addWidget(mark, index, 0, Qt.AlignVCenter)
            self._grid.addWidget(name, index, 1)
            self._grid.addWidget(detail, index, 2)
            self._grid.setColumnStretch(2, 1)
            self._rows[key] = (mark, name, detail)
        return self._rows[key]

    def render(self, checks):
        checks = list(checks)
        seen = set()
        for check in checks:
            mark, name, detail = self._row(check.key)
            mark.set_state(check.state)
            name.setText(check.label)
            tooltip = check.tooltip or check.detail
            detail.set_full_text(check.detail, tooltip)
            name.setToolTip(tooltip)
            set_state(detail, check.state)
            for widget in (mark, name, detail):
                widget.setVisible(True)
            seen.add(check.key)
        for key, widgets in self._rows.items():
            if key not in seen:
                for widget in widgets:
                    widget.setVisible(False)
        state, text = summarize(checks)
        self.summary.setText(text)
        set_state(self.summary, state)
        self._states = {check.key: check.state for check in checks}
        all_good = state == "ok"
        self.details_button.setVisible(all_good)
        self._set_rows_hidden(all_good and not self._operator_expanded, seen)

    def _toggle_details(self):
        self._operator_expanded = not self._operator_expanded
        self._set_rows_hidden(not self._operator_expanded, set(self._states))

    def _set_rows_hidden(self, hidden, keys):
        self._rows_hidden = hidden
        self.details_button.setText("Thu gọn" if not hidden else "Chi tiết")
        for key, widgets in self._rows.items():
            for widget in widgets:
                widget.setVisible(not hidden and key in keys)

    def rows_hidden(self):
        return self._rows_hidden

    def row_states(self):
        return dict(getattr(self, "_states", {}))
