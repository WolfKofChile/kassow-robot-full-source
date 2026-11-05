import unittest

from PySide6.QtWidgets import QApplication, QWidget

from kr810_gui.ui.process_controls import ProcessControls

TAUGHT = {
    "point_a_ready": True, "point_a_prime_ready": True, "point_b_ready": True, "point_b_prime_ready": True,
    "point_a": [1] * 7, "point_a_prime": [2] * 7, "point_b": [3] * 7, "point_b_prime": [4] * 7,
    "point_a_tcp": {"pos": [0, 0, 10], "rot": [0, 0, 0]},
    "point_a_prime_tcp": {"pos": [0, 0, 110], "rot": [0, 0, 0]},
    "point_b_tcp": {"pos": [100, 100, 10], "rot": [0, 0, 0]},
    "point_b_prime_tcp": {"pos": [100, 100, 110], "rot": [0, 0, 0]},
}


class Ros:
    app_enabled = True

    def __init__(self):
        self.start_pose_calls = []

    def reset_task(self):
        return True

    def check_start_pose(self, direction, source_approach):
        self.start_pose_calls.append((direction, list(source_approach)))
        return False, "robot is not at a known start pose: 12.0°"


def make_window(ros, data):
    window = QWidget()
    window.ros = ros
    window.custom_dialog = None
    window.get_speed = lambda: 10.0
    window.set_speed = lambda _value: None
    window.load_phase1_points = lambda: dict(data)
    window.open_custom = lambda: None
    window.start_pick_place = lambda *_a, **_k: None
    return window


class ReadinessPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt_app = QApplication.instance() or QApplication([])

    def test_panel_rows_come_from_existing_checks(self):
        ros = Ros()
        window = make_window(ros, TAUGHT)
        controls = ProcessControls(window)
        controls.build_panel()
        controls.render_readiness({"app_enabled": True, "system_state_age": 0.2, "kord_live": True,
                                   "process_state": "IDLE"}, force=True)
        rows = controls.readiness_panel.row_states()
        self.assertEqual(rows["points"], "ok")
        self.assertEqual(rows["geometry"], "ok")
        self.assertEqual(rows["start_pose"], "bad")
        self.assertEqual(rows["services"], "pending")
        self.assertEqual(ros.start_pose_calls[-1], ("A_TO_B", [2] * 7))

    def test_reverse_direction_checks_b_prime(self):
        ros = Ros()
        window = make_window(ros, TAUGHT)
        controls = ProcessControls(window)
        controls.build_panel()
        controls.direction_buttons["B_TO_A"].click()
        controls.render_readiness({"process_state": "IDLE"}, force=True)
        self.assertEqual(ros.start_pose_calls[-1], ("B_TO_A", [4] * 7))

    def test_backend_without_start_pose_check_is_pending(self):
        class BareRos:
            app_enabled = True

            def reset_task(self):
                return True

        window = make_window(BareRos(), {})
        controls = ProcessControls(window)
        controls.build_panel()
        controls.render_readiness({"process_state": "IDLE"}, force=True)
        rows = controls.readiness_panel.row_states()
        self.assertEqual(rows["start_pose"], "pending")
        self.assertEqual(rows["points"], "bad")

    def test_start_pose_check_exception_is_shown_as_pending(self):
        ros = Ros()
        ros.check_start_pose = lambda *_a: (_ for _ in ()).throw(RuntimeError("boom"))
        window = make_window(ros, TAUGHT)
        controls = ProcessControls(window)
        controls.build_panel()
        controls.render_readiness({"process_state": "IDLE"}, force=True)
        self.assertEqual(controls.readiness_panel.row_states()["start_pose"], "pending")


if __name__ == "__main__":
    unittest.main()


class StartPoseCacheTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt_app = QApplication.instance() or QApplication([])

    def test_cache_is_refreshed_when_feedback_becomes_fresh(self):
        ros = Ros()
        ros.feedback_fresh = False
        ros.check_start_pose = lambda direction, joints: (
            (True, "start pose OK") if ros.feedback_fresh else (False, "cannot verify")
        )
        window = make_window(ros, TAUGHT)
        controls = ProcessControls(window)
        controls.build_panel()
        controls.render_readiness({"process_state": "IDLE", "joint_feedback_age": None}, force=True)
        self.assertEqual(controls.readiness_panel.row_states()["start_pose"], "pending")
        ros.feedback_fresh = True
        controls.render_readiness({"process_state": "IDLE", "joint_feedback_age": 0.01})  # within 0.5 s
        self.assertEqual(controls.readiness_panel.row_states()["start_pose"], "ok")


class CorruptSavedPointsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt_app = QApplication.instance() or QApplication([])

    def test_corrupt_saved_points_never_raise(self):
        corrupt = dict(TAUGHT, point_a_prime=5, point_b_tcp={"pos": None, "rot": "x"})
        window = make_window(Ros(), corrupt)
        controls = ProcessControls(window)
        controls.build_panel()
        controls.render_readiness({"process_state": "IDLE"}, force=True)
        rows = controls.readiness_panel.row_states()
        self.assertEqual(rows["start_pose"], "pending")
        self.assertIn(rows["geometry"], ("bad", "pending"))


class ReadinessCompactTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt_app = QApplication.instance() or QApplication([])

    def _checks(self, start_ok):
        from kr810_gui.ui.readiness import evaluate_readiness
        status = {"app_enabled": True, "system_state_age": 0.1, "kord_live": True, "process_state": "IDLE"}
        points = {"A": True, "A'": True, "B": True, "B'": True}
        geometry = {"A": (True, ""), "B": (True, "")}
        return evaluate_readiness(status, points, geometry, (start_ok, ""), "robot")

    def test_all_ok_collapses_rows_but_any_problem_expands_them(self):
        from kr810_gui.ui.readiness_panel import ReadinessPanel
        panel = ReadinessPanel()
        panel.render(self._checks(True))
        self.assertTrue(panel.rows_hidden())
        panel.render(self._checks(False))
        self.assertFalse(panel.rows_hidden())

    def test_operator_can_open_details_when_all_ok(self):
        from kr810_gui.ui.readiness_panel import ReadinessPanel
        panel = ReadinessPanel()
        panel.render(self._checks(True))
        panel.details_button.click()
        self.assertFalse(panel.rows_hidden())
        panel.render(self._checks(True))
        self.assertFalse(panel.rows_hidden())
