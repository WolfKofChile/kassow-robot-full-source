"""The displayed estimate "setting x Master Speed" (display only)."""

import unittest

from kr810_gui.ui.run_panel import effective_speed_text


class EffectiveSpeedTextTests(unittest.TestCase):
    def test_known_master_speed(self):
        text = effective_speed_text(25.0, 50.0, 30.0)
        for part in ("7.5 deg/s", "15.0 mm/s", "30%", "≈"):
            self.assertIn(part, text)

    def test_unknown_master_speed_shows_no_made_up_numbers(self):
        for bad in (None, float("nan"), -5.0, "x"):
            with self.subTest(bad=bad):
                text = effective_speed_text(25.0, 50.0, bad)
                self.assertIn("chưa rõ", text)
                self.assertNotIn("≈", text)


if __name__ == "__main__":
    unittest.main()
