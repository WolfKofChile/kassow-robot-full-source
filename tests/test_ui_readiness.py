import unittest

from PySide6.QtWidgets import QApplication

from kr810_gui.settings.motion import STATE_STALE_SEC
from kr810_gui.ui.readiness import evaluate_readiness, joint_feedback_stale, summarize
from kr810_gui.ui.readiness_panel import ReadinessPanel


def ready(**overrides):
    return {"app_enabled": True, "system_state_age": 0.1, "kord_live": True, "mqtt_connected": True,
            "process_state": "IDLE", "joint_feedback_age": 0.02, "cell": {"holding": None}, **overrides}


def rows(status=None, **kw):
    return {c.key: c for c in evaluate_readiness(ready() if status is None else status, **{"home": "", **kw})}


class ReadinessTests(unittest.TestCase):
    def test_all_checks_pass(self):
        checks = rows(camera="", mqtt=True)
        self.assertEqual({c.state for k, c in checks.items() if k != "services"}, {"ok"})
        self.assertEqual(summarize(checks.values()), ("ok", "Đủ điều kiện phần mềm"))

    def test_each_failed_condition_is_shown(self):
        cases = {
            "enable": dict(status=ready(app_enabled=False)),
            "robot_state": dict(status=ready(system_state_age=STATE_STALE_SEC + 1)),
            "home": dict(home="robot chưa ở HOME (lệch 9.0°)"),
            "gripper": dict(status=ready(cell={"holding": {"by": "x"}})),
            "task": dict(status=ready(process_state="ERROR")),
            "list": dict(list_reason="khay chưa dạy ô nào"),
            "camera": dict(camera="camera chưa bật"),
            "mqtt": dict(status=ready(mqtt_connected=False), mqtt=True),
        }
        for key, kw in cases.items():
            with self.subTest(key):
                checks = rows(**kw)
                self.assertEqual(checks[key].state, "bad")
                self.assertEqual(summarize(checks.values())[0], "bad")

    def test_home_is_never_judged_on_stale_joints(self):
        checks = rows(ready(joint_feedback_age=None), home="mất dữ liệu khớp")
        self.assertEqual(checks["home"].state, "pending")
        self.assertTrue(joint_feedback_stale({"joint_feedback_age": "n/a"}))

    def test_camera_and_mqtt_rows_only_when_the_list_needs_them(self):
        self.assertFalse({"camera", "mqtt"} & set(rows()))

    def test_no_status_claims_nothing(self):
        checks = evaluate_readiness({})
        self.assertNotEqual(summarize(checks)[0], "ok")
        self.assertNotIn("an toàn", summarize(checks)[1])


class ReadinessPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt_app = QApplication.instance() or QApplication([])

    def test_collapsed_panel_shows_only_rows_with_a_problem(self):
        panel = ReadinessPanel()

        def shown():
            return {key for key, widgets in panel._rows.items() if not widgets[0].isHidden()}
        panel.render(rows().values())
        self.assertEqual(shown(), set())
        panel.render(rows(home="xa HOME").values())
        self.assertEqual(shown(), {"home"})
        panel.details_button.click()
        self.assertFalse(panel.rows_hidden())
        panel.render(rows().values())
        self.assertIn("enable", shown())


if __name__ == "__main__":
    unittest.main()
