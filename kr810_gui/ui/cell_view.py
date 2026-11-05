"""Center "cell view": the 3D model and, later, a camera + detection view.

``CameraView`` is a pure presentation widget prepared for a future camera /
YOLO integration: a producer (running on its own thread) hands it a QImage
and normalized detections through Qt signals. It has no camera, model or
network dependency, and vision is an observer only: nothing here feeds the
application's control flow. A future vision gate must live in
``RobotApplication`` and needs explicit approval.
"""

from dataclasses import dataclass

from PySide6.QtCore import QRectF, Qt, Signal
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import QHBoxLayout, QStackedWidget, QVBoxLayout, QWidget

from .theme import BG, BORDER, STATE_COLORS, TEXT_MUTED, segmented


@dataclass(frozen=True)
class Detection:
    """One detection with a box normalized to the frame (0..1)."""

    label: str
    confidence: float
    x: float
    y: float
    w: float
    h: float

    def __post_init__(self):
        values = (self.x, self.y, self.w, self.h)
        if any(v < 0.0 for v in values) or self.x + self.w > 1.0 or self.y + self.h > 1.0:
            raise ValueError("detection box must be normalized to 0..1")
        if not 0.0 <= self.confidence <= 1.0:
            raise ValueError("confidence must be within 0..1")


class CameraView(QWidget):
    EMPTY_TEXT = (
        "Camera chưa được cấu hình.\n"
        "Khi tích hợp, ảnh và kết quả YOLO chỉ quan sát, không điều khiển robot."
    )

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(240, 180)
        self._frame = None
        self._detections = []
        self._status = ("", "idle")

    def empty_text(self):
        return self.EMPTY_TEXT

    def set_frame(self, image):
        self._frame = image
        self.update()

    def set_detections(self, detections):
        self._detections = list(detections)
        self.update()

    def detections(self):
        return list(self._detections)

    def set_source_status(self, text, state="idle"):
        self._status = (str(text), state)
        self.update()

    def _frame_rect(self):
        if self._frame is None or self._frame.isNull():
            return QRectF()
        area = QRectF(self.rect()).adjusted(1, 1, -1, -1)
        scale = min(area.width() / self._frame.width(), area.height() / self._frame.height())
        w, h = self._frame.width() * scale, self._frame.height() * scale
        return QRectF(area.x() + (area.width() - w) / 2, area.y() + (area.height() - h) / 2, w, h)

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor(BG))
        target = self._frame_rect()
        if target.isNull():
            painter.setPen(QColor(TEXT_MUTED))
            painter.drawText(self.rect(), Qt.AlignCenter | Qt.TextWordWrap, self.EMPTY_TEXT)
        else:
            painter.drawImage(target, self._frame)
            box_color = QColor(STATE_COLORS["busy"][0])
            font = QFont(self.font())
            font.setPointSizeF(max(8.0, font.pointSizeF() - 1))
            font.setBold(True)
            painter.setFont(font)
            for det in self._detections:
                rect = QRectF(
                    target.x() + det.x * target.width(), target.y() + det.y * target.height(),
                    det.w * target.width(), det.h * target.height(),
                )
                painter.setPen(QPen(box_color, 2))
                painter.setBrush(Qt.NoBrush)
                painter.drawRect(rect)
                caption = f"{det.label} {det.confidence:.2f}"
                metrics = painter.fontMetrics()
                tag = QRectF(rect.x(), rect.y() - metrics.height() - 2, metrics.horizontalAdvance(caption) + 8,
                             metrics.height() + 2)
                painter.fillRect(tag, QColor(STATE_COLORS["busy"][1]))
                painter.setPen(box_color)
                painter.drawText(tag, Qt.AlignCenter, caption)
        text, state = self._status
        if text:
            painter.setPen(QColor(STATE_COLORS.get(state, STATE_COLORS["idle"])[0]))
            painter.drawText(self.rect().adjusted(10, 8, -10, -8), Qt.AlignTop | Qt.AlignRight, text)
        painter.setPen(QPen(QColor(BORDER), 1))
        painter.setBrush(Qt.NoBrush)
        painter.drawRoundedRect(QRectF(self.rect()).adjusted(0.5, 0.5, -0.5, -0.5), 8, 8)
        painter.end()


class CellView(QWidget):
    """Segmented switch over stacked views (3D now, camera later)."""

    view_changed = Signal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._keys = []
        self._titles = []
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)
        self._switch_row = QHBoxLayout()
        self._switch_row.setSpacing(0)
        layout.addLayout(self._switch_row)
        self._stack = QStackedWidget(self)
        layout.addWidget(self._stack, 1)
        self._buttons = {}
        self._group = None

    def add_view(self, key, title, widget):
        self._keys.append(key)
        self._titles.append(title)
        self._stack.addWidget(widget)
        self._rebuild_switch()
        return widget

    def _rebuild_switch(self):
        while self._switch_row.count():
            item = self._switch_row.takeAt(0)
            if item.widget() is not None:
                item.widget().deleteLater()
        self._buttons, self._group = segmented(list(zip(self._keys, self._titles)), self)
        for key, btn in self._buttons.items():
            btn.setProperty("size", "sm")
            btn.clicked.connect(lambda _checked=False, k=key: self.set_view(k))
            self._switch_row.addWidget(btn)
        self._switch_row.addStretch(1)
        current = self.current_key()
        if current in self._buttons:
            self._buttons[current].setChecked(True)

    def keys(self):
        return list(self._keys)

    def current_key(self):
        index = self._stack.currentIndex()
        return self._keys[index] if 0 <= index < len(self._keys) else None

    def set_view(self, key):
        index = self._keys.index(key)
        self._stack.setCurrentIndex(index)
        if key in self._buttons:
            self._buttons[key].setChecked(True)
        self.view_changed.emit(key)

    def add_toolbar_widget(self, widget):
        self._switch_row.addWidget(widget)
