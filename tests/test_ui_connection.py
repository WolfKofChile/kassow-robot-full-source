import unittest

from kr810_gui.settings.motion import STATE_STALE_SEC
from kr810_gui.ui.connection import connection_chips


class ConnectionChipTests(unittest.TestCase):
    def test_ros_chip_uses_system_state_age_not_joint_feedback(self):
        chips = connection_chips({"system_state_age": STATE_STALE_SEC + 1, "joint_feedback_age": 0.01,
                                  "robot_connected": True})
        text, state, tooltip = chips["ros"]
        self.assertEqual(state, "bad")
        self.assertIn("Mất", text)
        self.assertIn("SystemState", tooltip)

    def test_fresh_ros_and_live_kord(self):
        chips = connection_chips({"system_state_age": 0.2, "kord_live": True, "joint_source": "KORD direct",
                                  "joint_feedback_age": 0.01, "mqtt_connected": True})
        self.assertEqual(chips["ros"][1], "ok")
        self.assertEqual(chips["kord"][1], "ok")
        self.assertIn("KORD direct", chips["kord"][2])
        self.assertEqual(chips["mqtt"][1], "ok")

    def test_never_received_state(self):
        chips = connection_chips({"system_state_age": None, "kord_live": False, "mqtt_connected": False})
        self.assertEqual(chips["ros"][1], "bad")
        self.assertEqual(chips["kord"][1], "warn")
        self.assertEqual(chips["mqtt"][1], "bad")

    def test_master_speed_is_information_only(self):
        chips = connection_chips({"master_speed_pct": 100.0})
        text, state, tooltip = chips["tp"]
        self.assertIn("100%", text)
        self.assertEqual(state, "idle")
        self.assertIn("Teach Pendant", tooltip)
        self.assertIn("—", connection_chips({})["tp"][0])

    def test_empty_status_is_unknown_not_ok(self):
        chips = connection_chips({})
        self.assertTrue(all(state in ("idle", "bad", "warn") for _t, state, _tt in chips.values()))


class StatusChipWidgetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from PySide6.QtWidgets import QApplication
        cls.qt_app = QApplication.instance() or QApplication([])

    def test_chip_shows_words_and_a_painted_lamp(self):
        from kr810_gui.ui.widgets import StatusChip

        chip = StatusChip("ROS 2")
        chip.set_value("Live", "ok", "SystemState 0.1 s")
        self.assertEqual(chip.text(), "ROS 2  Live")
        self.assertEqual(chip.mark.state(), "ok")
        self.assertEqual(chip.property("state"), "ok")
        self.assertEqual(chip.toolTip(), "SystemState 0.1 s")
        self.assertNotIn("●", chip.text())

    def test_connection_values_have_no_glyphs(self):
        for text, _state, _tip in connection_chips({"system_state_age": 0.1, "kord_live": True}).values():
            self.assertNotIn("●", text)


if __name__ == "__main__":
    unittest.main()
