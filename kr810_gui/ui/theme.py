"""Dark industrial theme and small widget helpers for the operator UI.

All colours live here as tokens so every panel/dialog looks the same. Widgets
pick a look through Qt dynamic properties (``variant``, ``state``) instead of
inline style sheets, which keeps the layout code short and consistent.
"""

from pathlib import Path

from PySide6.QtCore import QCoreApplication, Qt, QTranslator
from PySide6.QtWidgets import QFrame, QLabel, QPushButton, QVBoxLayout

ASSET_DIR = Path(__file__).resolve().parent / "assets"
TOOL_COLUMN_PX = 440        # right-hand tab column: the run tab's content fits beside its scroll bar


# ---------------------------------------------------------------------------
# Tokens
# ---------------------------------------------------------------------------
BG = "#0e1116"
SURFACE = "#161a21"
SURFACE_2 = "#1d222b"
SURFACE_3 = "#252b36"
BORDER = "#2a313c"
BORDER_STRONG = "#3a4351"
TEXT = "#e7eaf0"
TEXT_MUTED = "#8a94a3"
TEXT_FAINT = "#5f6878"
ACCENT = "#3b82f6"
ACCENT_HOVER = "#5b97f8"
SUCCESS = "#22c55e"
SUCCESS_HOVER = "#3ad070"
WARNING = "#f59e0b"
WARNING_HOVER = "#f7ad33"
DANGER = "#ef4444"
DANGER_HOVER = "#f26363"

STATE_COLORS = {
    # state: (text, background, border)
    "ok": ("#86efac", "#0f2a1b", "#1f5a37"),
    "warn": ("#fcd34d", "#2b2210", "#5c4718"),
    "bad": ("#fca5a5", "#2d1414", "#6b2626"),
    # Cyan, not the Signal Blue action colour: "running" must not read as "selected".
    "busy": ("#67e8f9", "#0b2930", "#155e69"),
    "idle": ("#aeb6c2", SURFACE_2, BORDER),
}

FONT_STACK = '"Inter", "Segoe UI", "Ubuntu", "Noto Sans", sans-serif'
MONO_STACK = '"JetBrains Mono", "Ubuntu Mono", "DejaVu Sans Mono", monospace'


def _state_rules(selector):
    rules = []
    for state, (fg, bg, border) in STATE_COLORS.items():
        rules.append(
            f'{selector}[state="{state}"]{{color:{fg};background:{bg};border:1px solid {border};}}'
        )
    return "\n".join(rules)


def _text_rules(selector):
    return "\n".join(f'{selector}[state="{state}"]{{color:{fg};}}' for state, (fg, _bg, _b) in STATE_COLORS.items())


STYLE_SHEET = f"""
* {{ font-family: {FONT_STACK}; font-size: 13px; color: {TEXT}; }}
QMainWindow, QDialog {{ background: {BG}; }}
QWidget#Root {{ background: {BG}; }}
QToolTip {{ background: {SURFACE_3}; color: {TEXT}; border: 1px solid {BORDER_STRONG}; padding: 6px; }}

/* Cards ----------------------------------------------------------------- */
QFrame#Card {{ background: {SURFACE}; border: 1px solid {BORDER}; border-radius: 10px; }}
QFrame#ActionFooter {{ background: {SURFACE}; border: 1px solid {BORDER_STRONG}; border-radius: 10px; }}
QFrame#Header {{ background: {SURFACE}; border: 1px solid {BORDER}; border-radius: 10px; }}
QLabel#CardTitle {{ color: {TEXT_MUTED}; font-size: 11px; font-weight: 700; }}
QLabel#AppTitle {{ font-size: 17px; font-weight: 800; }}
QLabel#AppSubtitle {{ color: {TEXT_MUTED}; font-size: 12px; }}
QLabel#Muted {{ color: {TEXT_MUTED}; font-size: 12px; }}
QLabel#Hint {{ color: {TEXT_MUTED}; font-size: 12px; }}
QLabel#ViewerMessage {{ background: {BG}; border-radius: 10px; color: {TEXT_MUTED}; font-size: 14px; padding: 18px; }}
QLabel#StepNumber {{
    background: {SURFACE_2}; border: 1px solid {BORDER_STRONG}; border-radius: 11px;
    color: {TEXT}; font-weight: 800; font-size: 12px; min-width: 22px; max-width: 22px;
    min-height: 22px; max-height: 22px; padding: 0;
}}
QLabel#RowLabel {{ color: {TEXT}; font-size: 12px; }}
QLabel#RowDetail {{ color: {TEXT_MUTED}; font-size: 12px; }}
QLabel#RowDetail[state="bad"] {{ color: #fca5a5; }}
QLabel#RowDetail[state="warn"] {{ color: #fcd34d; }}
QLabel#StepTitle {{ color: {TEXT}; font-size: 12px; font-weight: 600; }}
QLabel#StepTitle[state="pending"] {{ color: {TEXT_MUTED}; font-weight: 400; }}
QLabel#StepTitle[state="busy"] {{ color: #67e8f9; font-weight: 700; }}
QLabel#StepTitle[state="bad"] {{ color: #fca5a5; font-weight: 700; }}
QLabel#StepTitle[state="warn"] {{ color: #fcd34d; font-weight: 700; }}
QLabel#StepDetail {{ color: {TEXT_MUTED}; font-size: 11px; padding-left: 0; }}
QLabel#StepTime {{ font-family: {MONO_STACK}; color: {TEXT_MUTED}; font-size: 11px; }}
QLabel#Caption {{ color: {TEXT_MUTED}; font-size: 11px; }}
QLabel#Value {{ font-family: {MONO_STACK}; font-size: 13px; font-weight: 600; }}
QLabel#BigValue {{ font-family: {MONO_STACK}; font-size: 15px; font-weight: 700; }}
QLabel#JointName {{ color: {TEXT_MUTED}; font-weight: 700; font-size: 12px; }}
QLabel#SectionLabel {{ color: {TEXT}; font-weight: 700; font-size: 12px; }}
QLabel#Banner {{ border-radius: 8px; padding: 8px 10px; font-weight: 600; }}
QFrame#Divider {{ background: {BORDER}; max-height: 1px; min-height: 1px; border: none; }}

/* Chips / pills (state driven) -------------------------------------------- */
QLabel#Chip {{ border-radius: 12px; padding: 4px 11px; font-size: 12px; font-weight: 700; }}
QLabel#Pill {{ border-radius: 8px; padding: 10px 12px; font-size: 16px; font-weight: 800; }}
QLabel#Badge {{ border-radius: 7px; padding: 6px 4px; font-size: 12px; font-weight: 700; }}
QFrame#StatusChip {{ border-radius: 12px; }}
QLabel#StatusChipText {{ font-size: 12px; font-weight: 700; background: transparent; border: none; }}
{_state_rules("QFrame#StatusChip")}
{_text_rules("QLabel#StatusChipText")}
{_state_rules("QLabel#Chip")}
{_state_rules("QLabel#Pill")}
{_state_rules("QLabel#Badge")}
{_state_rules("QLabel#Banner")}

/* Buttons ------------------------------------------------------------------ */
QPushButton {{
    background: {SURFACE_2}; border: 1px solid {BORDER_STRONG}; border-radius: 8px;
    padding: 7px 12px; min-height: 22px; font-weight: 600;
}}
QPushButton:hover {{ background: {SURFACE_3}; }}
QPushButton:pressed {{ background: {BORDER}; }}
QPushButton:disabled {{ color: {TEXT_FAINT}; background: {SURFACE}; border-color: {BORDER}; }}
QPushButton[variant="primary"] {{ background: {ACCENT}; border-color: {ACCENT}; color: white; }}
QPushButton[variant="primary"]:hover {{ background: {ACCENT_HOVER}; }}
QPushButton[variant="success"] {{ background: {SUCCESS}; border-color: {SUCCESS}; color: #06210f; font-weight: 800; }}
QPushButton[variant="success"]:hover {{ background: {SUCCESS_HOVER}; }}
QPushButton[variant="warning"] {{ background: {WARNING}; border-color: {WARNING}; color: #2a1a00; font-weight: 800; }}
QPushButton[variant="warning"]:hover {{ background: {WARNING_HOVER}; }}
QPushButton[variant="danger"] {{ background: {DANGER}; border-color: {DANGER}; color: white; font-weight: 800; }}
QPushButton[variant="danger"]:hover {{ background: {DANGER_HOVER}; }}
QPushButton[variant="ghost"] {{ background: transparent; border-color: {BORDER}; color: {TEXT_MUTED}; }}
QPushButton[variant="ghost"]:hover {{ color: {TEXT}; background: {SURFACE_2}; }}
QPushButton[variant="success"]:disabled, QPushButton[variant="primary"]:disabled,
QPushButton[variant="warning"]:disabled, QPushButton[variant="danger"]:disabled {{
    background: {SURFACE_2}; border-color: {BORDER}; color: {TEXT_FAINT};
}}
QPushButton[variant="reset"] {{ background: {ACCENT}; border-color: {ACCENT}; color: white; font-weight: 800; }}
QPushButton[variant="reset"]:hover {{ background: {ACCENT_HOVER}; }}
QPushButton[variant="stop"] {{ background: {SURFACE_2}; border: 1px solid {WARNING}; color: {WARNING}; font-weight: 800; }}
QPushButton[variant="stop"]:hover {{ background: #2b2210; }}
QPushButton:focus {{ outline: none; border-color: {ACCENT_HOVER}; }}
QPushButton[size="lg"] {{ min-height: 34px; font-size: 14px; }}
QPushButton[size="sm"] {{ padding: 4px 8px; min-height: 16px; font-size: 12px; }}
QPushButton[jog="true"] {{ font-size: 17px; font-weight: 800; padding: 2px 0; min-height: 24px; }}

/* Segmented control (checkable buttons in a row) -------------------------- */
QPushButton[segment="true"] {{ background: {SURFACE_2}; border-radius: 0; color: {TEXT_MUTED}; }}
QPushButton[segment="true"][first="true"] {{ border-top-left-radius: 8px; border-bottom-left-radius: 8px; }}
QPushButton[segment="true"][last="true"] {{ border-top-right-radius: 8px; border-bottom-right-radius: 8px; }}
QPushButton[segment="true"]:checked {{ background: {ACCENT}; border-color: {ACCENT}; color: white; }}

/* Header enable toggle ------------------------------------------------------ */
QPushButton#EnableToggle {{ min-width: 140px; min-height: 30px; font-weight: 800; }}
/* ON is an outline, not a solid fill: a software gate must not look like a "safe" lamp. */
QPushButton#EnableToggle:checked {{ background: #0f2a1b; border: 2px solid {SUCCESS}; color: #86efac; }}

/* Inputs ------------------------------------------------------------------- */
QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox {{
    background: {BG}; border: 1px solid {BORDER_STRONG}; border-radius: 7px;
    padding: 5px 8px; min-height: 20px; selection-background-color: {ACCENT};
}}
QLineEdit:focus, QDoubleSpinBox:focus, QSpinBox:focus {{ border-color: {ACCENT}; }}
QLineEdit:disabled, QDoubleSpinBox:disabled {{ color: {TEXT_FAINT}; }}
QDoubleSpinBox::up-button, QDoubleSpinBox::down-button, QSpinBox::up-button, QSpinBox::down-button {{
    width: 18px; background: {SURFACE_2}; border: none;
}}
QDoubleSpinBox::up-button:hover, QDoubleSpinBox::down-button:hover,
QSpinBox::up-button:hover, QSpinBox::down-button:hover {{ background: {SURFACE_3}; }}
QDoubleSpinBox::up-arrow, QSpinBox::up-arrow {{ image: url({(ASSET_DIR / "arrow_up.svg").as_posix()}); width: 10px; height: 6px; }}
QDoubleSpinBox::down-arrow, QSpinBox::down-arrow {{ image: url({(ASSET_DIR / "arrow_down.svg").as_posix()}); width: 10px; height: 6px; }}
QCheckBox {{ spacing: 8px; }}
QCheckBox::indicator {{ width: 16px; height: 16px; border-radius: 4px; border: 1px solid {BORDER_STRONG}; background: {BG}; }}
QCheckBox::indicator:checked {{ background: {ACCENT}; border-color: {ACCENT}; }}
QSlider::groove:horizontal {{ height: 5px; background: {BORDER_STRONG}; border-radius: 2px; }}
QSlider::sub-page:horizontal {{ background: {ACCENT}; border-radius: 2px; }}
QSlider::handle:horizontal {{ background: {TEXT}; width: 16px; margin: -6px 0; border-radius: 8px; }}

/* Tabs --------------------------------------------------------------------- */
QTabWidget::pane {{ border: none; background: transparent; top: -1px; }}
QTabBar::tab {{
    background: transparent; color: {TEXT_MUTED}; padding: 9px 14px; margin-right: 2px;
    border: none; border-bottom: 2px solid transparent; font-weight: 700;
}}
QTabBar::tab:hover {{ color: {TEXT}; }}
QTabBar::tab:selected {{ color: {TEXT}; border-bottom: 2px solid {ACCENT}; }}

QPushButton#TabButton {{
    background: transparent; color: {TEXT_MUTED}; padding: 7px 2px; border: none; border-radius: 0;
    border-bottom: 2px solid {BORDER}; font-size: 12px; font-weight: 700;
}}
QPushButton#TabButton:hover {{ color: {TEXT}; }}
QPushButton#TabButton:checked {{ color: {TEXT}; border-bottom: 2px solid {ACCENT}; }}

QPushButton#SlotButton {{ padding: 10px 2px; font-size: 12px; font-weight: 700; color: {TEXT_MUTED}; }}
QPushButton#SlotButton[state="ok"] {{ color: #86efac; background: #0f2a1b; border-color: #1f5a37; }}
QPushButton#SlotButton[state="warn"] {{ color: #fcd34d; background: #2d230d; border-color: #6b531a; }}
QPushButton#SlotButton[state="busy"] {{ color: #bfdbfe; background: #10213f; border: 2px solid {ACCENT}; }}

/* Log + scroll ------------------------------------------------------------- */
QTextEdit#Log {{
    background: {BG}; border: 1px solid {BORDER}; border-radius: 8px;
    font-family: {MONO_STACK}; font-size: 12px; color: #c9d1dc; padding: 4px;
}}
QScrollArea {{ background: transparent; border: none; }}
QScrollArea > QWidget > QWidget {{ background: transparent; }}
QScrollBar:vertical {{ background: transparent; width: 10px; margin: 2px; }}
QScrollBar::handle:vertical {{ background: {BORDER_STRONG}; border-radius: 4px; min-height: 30px; }}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{ height: 0; }}
QScrollBar:horizontal {{ background: transparent; height: 10px; margin: 2px; }}
QScrollBar::handle:horizontal {{ background: {BORDER_STRONG}; border-radius: 4px; min-width: 30px; }}
QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal {{ width: 0; }}
QScrollBar::add-page, QScrollBar::sub-page {{ background: transparent; }}
QMessageBox QLabel {{ font-size: 13px; }}

/* Tables (cycle history) --------------------------------------------------- */
QTableWidget {{
    background: {BG}; alternate-background-color: {SURFACE}; border: 1px solid {BORDER};
    border-radius: 8px; gridline-color: {BORDER}; font-size: 12px;
    selection-background-color: {SURFACE_3}; selection-color: {TEXT};
}}
QHeaderView::section {{
    background: {SURFACE_2}; color: {TEXT_MUTED}; border: none; border-bottom: 1px solid {BORDER};
    padding: 5px 6px; font-size: 11px; font-weight: 700;
}}
QTableCornerButton::section {{ background: {SURFACE_2}; border: none; }}
"""


# ---------------------------------------------------------------------------
# Vietnamese standard dialog buttons
# ---------------------------------------------------------------------------
_DIALOG_BUTTONS_VI = {
    "&Yes": "&Có",
    "&No": "&Không",
    "Cancel": "Hủy",
    "&Cancel": "&Hủy",
    "Close": "Đóng",
    "&Close": "&Đóng",
}


class _DialogButtonTranslator(QTranslator):
    """Translate Qt's standard dialog button labels (no qtbase_vi.qm ships with Qt)."""

    def translate(self, context, source_text, disambiguation=None, n=-1):
        # PySide cannot return a *null* QString, and an empty string would
        # blank every other label, so untouched texts come back unchanged.
        if context == "QPlatformTheme" and source_text in _DIALOG_BUTTONS_VI:
            return _DIALOG_BUTTONS_VI[source_text]
        return source_text


def install_vietnamese_dialog_buttons(app):
    """Install the button translator on ``app`` and return it (keep a reference)."""
    translator = _DialogButtonTranslator(app)
    QCoreApplication.installTranslator(translator)
    return translator


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
def repolish(widget):
    style = widget.style()
    style.unpolish(widget)
    style.polish(widget)
    widget.update()


def set_state(widget, state):
    """Apply one of ok / warn / bad / busy / idle to a chip, pill, badge or banner."""
    if widget.property("state") != state:
        widget.setProperty("state", state)
        repolish(widget)


def button(text, variant=None, size=None, tooltip=None, parent=None):
    btn = QPushButton(text, parent)
    if variant:
        btn.setProperty("variant", variant)
    if size:
        btn.setProperty("size", size)
    if tooltip:
        btn.setToolTip(tooltip)
    btn.setCursor(Qt.PointingHandCursor)
    return btn


def label(text="", object_name=None, parent=None, wrap=False):
    widget = QLabel(text, parent)
    if object_name:
        widget.setObjectName(object_name)
    if wrap:
        widget.setWordWrap(True)
    return widget


def show_text(widget, text):
    """Set a label's text and hide it while empty, so an empty line takes no room."""
    widget.setText(text)
    widget.setVisible(bool(text))


def chip(text, state="idle", parent=None):
    widget = label(text, "Chip", parent)
    widget.setAlignment(Qt.AlignCenter)
    set_state(widget, state)
    return widget


def card(title=None, parent=None, spacing=8, margins=(14, 12, 14, 14)):
    """Return ``(frame, layout)`` for a titled surface."""
    frame = QFrame(parent)
    frame.setObjectName("Card")
    layout = QVBoxLayout(frame)
    layout.setContentsMargins(*margins)
    layout.setSpacing(spacing)
    if title:
        layout.addWidget(label(title.upper(), "CardTitle"))
    return frame, layout


def divider(parent=None):
    line = QFrame(parent)
    line.setObjectName("Divider")
    line.setFrameShape(QFrame.NoFrame)
    return line


def segmented(options, parent=None):
    """Create a row of mutually exclusive checkable buttons.

    ``options`` is a sequence of ``(key, text)``. Returns ``(buttons_by_key,
    QButtonGroup)``; the caller adds the buttons to its own layout.
    """
    from PySide6.QtWidgets import QButtonGroup

    group = QButtonGroup(parent)
    group.setExclusive(True)
    buttons = {}
    for index, (key, text) in enumerate(options):
        btn = QPushButton(text, parent)
        btn.setCheckable(True)
        btn.setCursor(Qt.PointingHandCursor)
        btn.setProperty("segment", "true")
        if index == 0:
            btn.setProperty("first", "true")
        if index == len(options) - 1:
            btn.setProperty("last", "true")
        group.addButton(btn, index)
        buttons[key] = btn
    return buttons, group
