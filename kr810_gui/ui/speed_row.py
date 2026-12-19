"""Easy speed input: big -/+ buttons and a slider around the existing spin box, plus Slow / Medium / Fast presets."""

from PySide6.QtCore import QEvent, QObject, Qt
from PySide6.QtWidgets import QAbstractSpinBox, QGridLayout, QHBoxLayout, QSlider, QWidget

from .theme import button, label, segmented


class _Guard(QObject):
    """No value change by the mouse wheel while the tab scrolls; the row follows the box's enabled state."""

    def __init__(self, row, box):
        super().__init__(row)
        self.row, self.box = row, box

    def eventFilter(self, obj, event):
        if event.type() == QEvent.Wheel:
            event.ignore()
            return True
        if obj is self.box and event.type() == QEvent.EnabledChange:
            for w in self.row.extras:
                w.setEnabled(self.box.isEnabled())
        return False


def speed_row(text, box, step):
    row = QWidget()
    grid = QGridLayout(row)
    grid.setContentsMargins(0, 0, 0, 0)
    grid.setHorizontalSpacing(8)
    grid.setVerticalSpacing(4)
    box.setButtonSymbols(QAbstractSpinBox.ButtonSymbols.NoButtons)
    box.setAttribute(Qt.WA_InputMethodEnabled, False)   # an IME (ibus-Unikey) would hold typed digits back
    box.lineEdit().setAttribute(Qt.WA_InputMethodEnabled, False)
    box.setAlignment(Qt.AlignCenter)
    box.setFixedWidth(104)
    slider = QSlider(Qt.Horizontal)
    slider.setRange(round(box.minimum()), round(box.maximum()))
    slider.setValue(round(box.value()))
    slider.setMinimumHeight(26)
    minus, plus = button("−"), button("+")
    for b, sign in ((minus, -1), (plus, 1)):
        b.setProperty("jog", "true")
        b.setFixedSize(40, 32)
        b.setAutoRepeat(True)
        b.clicked.connect(lambda _=False, s=sign: box.setValue(box.value() + s * step))

    def show(value):   # box -> slider
        slider.blockSignals(True)
        slider.setValue(round(value))
        slider.blockSignals(False)

    def moved(value):  # slider -> box: shown while dragging, applied once on release
        box.blockSignals(slider.isSliderDown())
        box.setValue(float(value))
        box.blockSignals(False)
    box.valueChanged.connect(show)
    slider.valueChanged.connect(moved)
    slider.sliderReleased.connect(lambda: box.valueChanged.emit(box.value()))
    grid.addWidget(label(text, "RowLabel"), 0, 0, 1, 2)
    grid.addWidget(box, 0, 2, 1, 2, Qt.AlignRight)
    grid.addWidget(minus, 1, 0)
    grid.addWidget(slider, 1, 1, 1, 2)
    grid.addWidget(plus, 1, 3)
    grid.setColumnStretch(1, 1)
    row.extras = (minus, slider, plus)
    guard = _Guard(row, box)
    for w in (box, slider):
        w.installEventFilter(guard)
    return row


def preset_row(parent, boxes, presets):
    """``presets``: ((name, (value per box...)), ...). No segment is lit when the values match no preset."""
    buttons, group = segmented([(n, n) for n, _ in presets], parent)
    row = QHBoxLayout()
    row.setSpacing(0)
    for name, values in presets:
        buttons[name].clicked.connect(lambda _=False, v=values: [b.setValue(x) for b, x in zip(boxes, v)])
        row.addWidget(buttons[name], 1)

    def refresh(*_):
        group.setExclusive(False)
        for name, values in presets:
            buttons[name].setChecked(all(abs(b.value() - x) < 0.05 for b, x in zip(boxes, values)))
        group.setExclusive(True)
    for b in boxes:
        b.valueChanged.connect(refresh)
    refresh()
    row.buttons, row.group = buttons, group
    return row
