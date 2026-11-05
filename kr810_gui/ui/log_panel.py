"""Operator log card: level marker, issue filter, collapse, clear."""

import html

from PySide6.QtWidgets import QFrame, QHBoxLayout, QTextBrowser, QVBoxLayout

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

        self.view = QTextBrowser(self)
        self.view.setObjectName("Log")
        self.view.setReadOnly(True)
        self.view.setOpenLinks(False)  # "(+n dòng)" links only expand entries in place
        self.view.setOpenExternalLinks(False)
        self.view.anchorClicked.connect(self._on_anchor)
        self._expanded = set()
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
        expanded = entry.id in self._expanded
        more = ""
        if entry.extra_lines:
            link_text = "thu gọn" if expanded else f"+{entry.extra_lines} dòng"
            more = f' <a href="entry:{entry.id}" style="color:{TEXT_MUTED}">({link_text})</a>'
        text = html.escape(entry.first_line)
        text_color = color if entry.level in ("error", "warn") else "#c9d1dc"
        body = (
            f'<span style="color:{TEXT_MUTED}">{entry.clock}</span>&nbsp;&nbsp;{tag_html}&nbsp;'
            f'<span style="color:{text_color}">{text}</span>{more}'
        )
        if expanded:
            indent = "&nbsp;" * 18
            for line in entry.text.split("\n")[1:]:
                body += f'<br><span style="color:{TEXT_MUTED}">{indent}{html.escape(line)}</span>'
        return body

    def _on_anchor(self, url):
        text = url.toString()
        if text.startswith("entry:"):
            try:
                self.toggle_entry(int(text.split(":", 1)[1]))
            except ValueError:
                pass

    def toggle_entry(self, entry_id):
        """Show or hide the full text of a multi-line entry."""
        live = self.model.ids()
        self._expanded &= live
        if entry_id not in live:
            return
        if entry_id in self._expanded:
            self._expanded.discard(entry_id)
        else:
            self._expanded.add(entry_id)
        bar = self.view.verticalScrollBar()
        position = bar.value()
        self._rerender()
        bar.setValue(position)

    def expanded_ids(self):
        return set(self._expanded)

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
        self._expanded.clear()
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
