"""Operator log card: level marker, issue filter, collapse, clear."""

import html

from PySide6.QtWidgets import QFrame, QHBoxLayout, QTextEdit, QVBoxLayout

from .log_model import LogModel
from .theme import STATE_COLORS, TEXT_MUTED, button, label, segmented
from .widgets import ElidedLabel

LEVEL_TAG = {
    "error": ("LỖI", STATE_COLORS["bad"][0]),
    "warn": ("CHÚ Ý", STATE_COLORS["warn"][0]),
    "ok": ("XONG", STATE_COLORS["ok"][0]),
    "info": ("", TEXT_MUTED),
}


class LogPanel(QFrame):
    def __init__(self, parent=None, max_entries=3000):
        super().__init__(parent)
        self.setObjectName("Card")
        self.model = LogModel(max_entries)
        self._filter = "all"
        self.user_toggled = False
        layout = QVBoxLayout(self)
        layout.setContentsMargins(12, 8, 12, 10)
        layout.setSpacing(6)

        top = QHBoxLayout()
        top.setSpacing(8)
        top.addWidget(label("NHẬT KÝ", "CardTitle", self))
        self.filter_buttons, _group = segmented((("all", "Tất cả"), ("issues", "Cảnh báo && lỗi")), self)
        segments = QHBoxLayout()
        segments.setSpacing(0)
        for key, btn in self.filter_buttons.items():
            btn.setProperty("size", "sm")
            btn.clicked.connect(lambda _checked=False, k=key: self.set_filter(k))
            segments.addWidget(btn)
        self.filter_buttons["all"].setChecked(True)
        top.addLayout(segments)
        self.latest = ElidedLabel("", "LogLatest", self)
        top.addWidget(self.latest, 10)
        top.addStretch(1)  # keeps the buttons compact when the latest line is hidden
        self.collapse_button = button("Thu gọn", "ghost", "sm", parent=self)
        self.collapse_button.clicked.connect(self._toggle_by_operator)
        top.addWidget(self.collapse_button)
        clear_button = button("Xóa", "ghost", "sm", parent=self)
        clear_button.clicked.connect(self.clear)
        top.addWidget(clear_button)
        layout.addLayout(top)

        self.view = QTextEdit(self)
        self.view.setObjectName("Log")
        self.view.setReadOnly(True)
        self.view.document().setMaximumBlockCount(int(max_entries))  # same cap as the model
        self.view.setMinimumHeight(72)
        self.view.setMaximumHeight(132)
        layout.addWidget(self.view)
        self.latest.hide()
        self._update_counter()

    # ------------------------------------------------------------------
    def _html(self, entry):
        tag, color = LEVEL_TAG[entry.level]
        tag_html = f'<span style="color:{color};font-weight:700">{tag:<6}</span>'.replace(" ", "&nbsp;")
        if not tag:
            tag_html = "&nbsp;" * 6
        more = f' <span style="color:{TEXT_MUTED}">(+{entry.extra_lines} dòng)</span>' if entry.extra_lines else ""
        text = html.escape(entry.first_line)
        text_color = color if entry.level in ("error", "warn") else "#c9d1dc"
        return (
            f'<span style="color:{TEXT_MUTED}">{entry.clock}</span>&nbsp;&nbsp;{tag_html}&nbsp;'
            f'<span style="color:{text_color}">{text}</span>{more}'
        )

    def add(self, text, when=None):
        entry = self.model.add(text, when)
        if LogModel.matches(entry, self._filter):
            self.view.append(self._html(entry))
        self.latest.set_full_text(f"{entry.clock}  {entry.first_line}", entry.text)
        self._update_counter()
        return entry

    def set_filter(self, key):
        self._filter = key if key in LogModel.FILTERS else "all"
        self.filter_buttons[self._filter].setChecked(True)
        self._rerender()

    def _rerender(self):
        self.view.clear()
        for entry in self.model.visible(self._filter):
            self.view.append(self._html(entry))

    def clear(self):
        self.model.clear()
        self.view.clear()
        self.latest.set_full_text("")
        self._update_counter()

    def _toggle_by_operator(self):
        self.user_toggled = True
        self.set_collapsed(not self.view.isHidden())

    def set_collapsed(self, collapsed):
        self.view.setVisible(not collapsed)
        self.latest.setVisible(collapsed)
        self.collapse_button.setText("Mở rộng" if collapsed else "Thu gọn")

    def _update_counter(self):
        counts = self.model.counts()
        issues = counts["error"] + counts["warn"]
        self.filter_buttons["issues"].setText(f"Cảnh báo && lỗi  {issues}" if issues else "Cảnh báo && lỗi")
