"""Small painted widgets shared by the operator panels.

Icons are drawn with QPainter in one stroke weight instead of Unicode glyphs,
so they render identically regardless of the installed fonts.
"""

from PySide6.QtCore import QPointF, QRectF, QSize, Qt
from PySide6.QtGui import QColor, QFontMetrics, QPainter, QPainterPath, QPen
from PySide6.QtWidgets import QFrame, QHBoxLayout, QLabel, QSizePolicy, QWidget

from .theme import BORDER_STRONG, STATE_COLORS, TEXT_FAINT, repolish

MARK_STATES = ("ok", "warn", "bad", "busy", "idle", "pending")


class StatusMark(QWidget):
    """A 14 px state indicator: check, cross, alert, running dot or pending dash."""

    def __init__(self, state="pending", size=14, parent=None):
        super().__init__(parent)
        self._state = state
        self._size = size
        self.setFixedSize(size, size)

    def state(self):
        return self._state

    def set_state(self, state):
        if state not in MARK_STATES:
            state = "pending"
        if state != self._state:
            self._state = state
            self.update()

    def sizeHint(self):
        return QSize(self._size, self._size)

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        size = float(self._size)
        rect = QRectF(1.0, 1.0, size - 2.0, size - 2.0)
        state = self._state
        if state in STATE_COLORS and state not in ("idle",):
            fg, bg, border = STATE_COLORS[state]
        else:
            fg, bg, border = TEXT_FAINT, "transparent", BORDER_STRONG
        painter.setPen(QPen(QColor(border if state != "ok" else fg), 1.2))
        painter.setBrush(QColor(bg) if bg != "transparent" else Qt.NoBrush)
        painter.drawEllipse(rect)

        pen = QPen(QColor(fg), 1.6, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
        painter.setPen(pen)
        painter.setBrush(Qt.NoBrush)
        c = size / 2.0
        u = size / 14.0
        if state == "ok":
            path = QPainterPath(QPointF(c - 3.2 * u, c + 0.2 * u))
            path.lineTo(c - 0.8 * u, c + 2.6 * u)
            path.lineTo(c + 3.4 * u, c - 2.4 * u)
            painter.drawPath(path)
        elif state == "bad":
            d = 2.6 * u
            painter.drawLine(QPointF(c - d, c - d), QPointF(c + d, c + d))
            painter.drawLine(QPointF(c - d, c + d), QPointF(c + d, c - d))
        elif state == "warn":
            painter.drawLine(QPointF(c, c - 3.2 * u), QPointF(c, c + 0.8 * u))
            painter.drawPoint(QPointF(c, c + 3.0 * u))
        elif state == "busy":
            painter.setBrush(QColor(fg))
            painter.setPen(Qt.NoPen)
            painter.drawEllipse(QPointF(c, c), 2.4 * u, 2.4 * u)
        else:
            painter.drawLine(QPointF(c - 2.4 * u, c), QPointF(c + 2.4 * u, c))
        painter.end()


class ElidedLabel(QLabel):
    """Single-line label that elides on the right and keeps the full text as tooltip."""

    def __init__(self, text="", object_name=None, parent=None):
        super().__init__(parent)
        if object_name:
            self.setObjectName(object_name)
        self._full = ""
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.set_full_text(text)

    def full_text(self):
        return self._full

    def set_full_text(self, text, tooltip=None):
        self._full = str(text)
        self.setToolTip(tooltip if tooltip else self._full)
        self._elide()

    def setText(self, text):  # noqa: N802 - Qt naming
        self.set_full_text(text)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._elide()

    def _elide(self):
        width = max(0, self.width())
        metrics = QFontMetrics(self.font())
        super().setText(metrics.elidedText(self._full, Qt.ElideRight, width) if width else self._full)


class StatusChip(QFrame):
    """Capsule with a painted lamp, a fixed title and a value: ``[o] ROS 2  Live``."""

    def __init__(self, title, parent=None):
        super().__init__(parent)
        self.setObjectName("StatusChip")
        self._title = str(title)
        layout = QHBoxLayout(self)
        layout.setContentsMargins(8, 4, 10, 4)
        layout.setSpacing(5)
        self.mark = StatusMark("idle", 12, self)
        self._label = QLabel(self)
        self._label.setObjectName("StatusChipText")
        layout.addWidget(self.mark)
        layout.addWidget(self._label)
        self.set_value("—", "idle")

    def text(self):
        return self._label.text()

    def set_compact(self, compact):
        """Tighter padding for narrow windows; text and lamp are unchanged."""
        layout = self.layout()
        if compact:
            layout.setContentsMargins(6, 4, 7, 4)
            layout.setSpacing(4)
        else:
            layout.setContentsMargins(8, 4, 10, 4)
            layout.setSpacing(5)

    def set_value(self, value, state, tooltip=""):
        self._label.setText(f"{self._title}  {value}")
        self.setToolTip(tooltip)
        self.mark.set_state(state)
        if self.property("state") != state:
            self.setProperty("state", state)
            self._label.setProperty("state", state)
            repolish(self)
            repolish(self._label)
