import inspect
import unittest
from pathlib import Path

from PySide6.QtCore import QCoreApplication
from PySide6.QtWidgets import QApplication

from kr810_gui.ui import theme


class ThemeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt_app = QApplication.instance() or QApplication([])

    def test_browser_like_surfaces_are_themed(self):
        css = theme.STYLE_SHEET
        self.assertIn("QScrollBar:horizontal", css)
        self.assertIn("::up-arrow", css)
        self.assertIn("::down-arrow", css)

    def test_spin_arrow_assets_exist_and_are_referenced_by_absolute_path(self):
        for name in ("arrow_up.svg", "arrow_down.svg"):
            path = theme.ASSET_DIR / name
            self.assertTrue(path.is_file(), path)
            self.assertIn(path.as_posix(), theme.STYLE_SHEET)

    def test_reset_variant_is_an_action_not_fault_red(self):
        css = theme.STYLE_SHEET
        self.assertIn('QPushButton[variant="reset"]', css)
        reset_rule = css.split('QPushButton[variant="reset"]', 1)[1].split("}", 1)[0]
        self.assertNotIn(theme.DANGER, reset_rule)

    def test_busy_state_is_distinct_from_the_action_accent(self):
        fg, bg, border = theme.STATE_COLORS["busy"]
        self.assertNotIn(theme.ACCENT.lower(), (fg.lower(), bg.lower(), border.lower()))
        self.assertNotEqual(fg.lower(), "#93c5fd")

    def test_enable_toggle_on_is_outline_not_solid_fill(self):
        rule = theme.STYLE_SHEET.split("QPushButton#EnableToggle:checked", 1)[1].split("}", 1)[0]
        self.assertNotIn(f"background: {theme.SUCCESS}", rule)
        self.assertIn(theme.SUCCESS, rule)

    def test_dialog_buttons_are_vietnamese(self):
        translator = theme.install_vietnamese_dialog_buttons(self.qt_app)
        try:
            self.assertEqual(QCoreApplication.translate("QPlatformTheme", "&Yes"), "&Có")
            self.assertEqual(QCoreApplication.translate("QPlatformTheme", "&No"), "&Không")
            self.assertEqual(QCoreApplication.translate("QPlatformTheme", "Cancel"), "Hủy")
            self.assertEqual(QCoreApplication.translate("Other", "&Yes"), "&Yes")
        finally:
            QCoreApplication.removeTranslator(translator)


class CopyConsistencyTests(unittest.TestCase):
    def test_ampersand_in_button_text_is_escaped(self):
        import kr810_gui.ui.mqtt_panel as mqtt_panel

        source = inspect.getsource(mqtt_panel)
        self.assertNotIn('"Áp dụng & lưu"', source)
        self.assertIn('"Áp dụng && lưu"', source)

    def test_stop_jog_uses_the_stop_variant(self):
        import kr810_gui.ui.main_window as main_window

        self.assertIn('button("Dừng jog", "stop"', inspect.getsource(main_window))

    def test_no_glyph_icons_in_state_widgets(self):
        import kr810_gui.ui.mqtt_panel as mqtt_panel
        import kr810_gui.ui.teach_controls as teach_controls

        self.assertNotIn("●  Đã kết nối", inspect.getsource(mqtt_panel))
        self.assertNotIn('"✓ sẵn sàng"', inspect.getsource(teach_controls))

    def test_teach_guide_step_chip_is_not_clipped(self):
        import kr810_gui.ui.teach_controls as teach_controls

        source = inspect.getsource(teach_controls)
        self.assertNotIn("badge.setFixedWidth(28)", source)

    def test_viewer_fallback_has_no_raw_hex_and_vietnamese_copy(self):
        source = (
            Path(__file__).resolve().parents[1] / "kr810_gui" / "visualization" / "viewer.py"
        ).read_text(encoding="utf-8")
        self.assertNotIn("background:#0e1116", source)
        self.assertIn("Điều khiển robot vẫn hoạt động", source)


if __name__ == "__main__":
    unittest.main()
