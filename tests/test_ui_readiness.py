import unittest

from kr810_gui.settings.motion import STATE_STALE_SEC
from kr810_gui.ui.readiness import evaluate_readiness, summarize

ALL_POINTS = {"A": True, "A'": True, "B": True, "B'": True}
GOOD_GEOMETRY = {"A": (True, "ΔZ=100"), "B": (True, "ΔZ=100")}


def ready_status(**overrides):
    status = {
        "app_enabled": True,
        "system_state_age": 0.1,
        "kord_live": True,
        "mqtt_connected": True,
        "process_state": "IDLE",
        "joint_feedback_age": 0.02,
    }
    status.update(overrides)
    return status


def rows(checks):
    return {check.key: check for check in checks}


class ReadinessTests(unittest.TestCase):
    def test_all_existing_checks_pass_gives_software_ready_summary(self):
        checks = evaluate_readiness(
            ready_status(), ALL_POINTS, GOOD_GEOMETRY, (True, "start pose OK"), "robot"
        )
        self.assertEqual(
            [c.key for c in checks],
            ["enable", "robot_state", "kord", "points", "geometry", "start_pose", "task", "services"],
        )
        state, text = summarize(checks)
        self.assertEqual(state, "ok")
        self.assertIn("phần mềm", text)
        self.assertNotIn("an toàn", text.lower())

    def test_preflight_only_services_are_never_shown_as_passed(self):
        checks = rows(evaluate_readiness(ready_status(), ALL_POINTS, GOOD_GEOMETRY, (True, ""), "robot"))
        self.assertEqual(checks["services"].state, "pending")

    def test_mqtt_row_only_in_mqtt_mode(self):
        robot = rows(evaluate_readiness(ready_status(), ALL_POINTS, GOOD_GEOMETRY, (True, ""), "robot"))
        mqtt = rows(evaluate_readiness(ready_status(mqtt_connected=False), ALL_POINTS, GOOD_GEOMETRY, (True, ""), "mqtt"))
        self.assertNotIn("mqtt", robot)
        self.assertEqual(mqtt["mqtt"].state, "bad")

    def test_disabled_gate_and_stale_state_fail(self):
        checks = rows(evaluate_readiness(
            ready_status(app_enabled=False, system_state_age=STATE_STALE_SEC + 0.5),
            ALL_POINTS, GOOD_GEOMETRY, (True, ""), "robot",
        ))
        self.assertEqual(checks["enable"].state, "bad")
        self.assertEqual(checks["robot_state"].state, "bad")
        state, text = summarize(checks.values())
        self.assertEqual(state, "bad")
        self.assertIn("2", text)

    def test_never_received_state_is_not_ok(self):
        checks = rows(evaluate_readiness(ready_status(system_state_age=None), ALL_POINTS, GOOD_GEOMETRY, (True, ""), "robot"))
        self.assertEqual(checks["robot_state"].state, "bad")

    def test_kord_not_live_is_a_warning_because_the_task_reconnects(self):
        checks = rows(evaluate_readiness(ready_status(kord_live=False), ALL_POINTS, GOOD_GEOMETRY, (True, ""), "robot"))
        self.assertEqual(checks["kord"].state, "warn")

    def test_missing_points_fail_and_geometry_is_pending(self):
        points = dict(ALL_POINTS, **{"B'": False})
        checks = rows(evaluate_readiness(ready_status(), points, {}, None, "robot"))
        self.assertEqual(checks["points"].state, "bad")
        self.assertIn("B'", checks["points"].detail)
        self.assertEqual(checks["geometry"].state, "pending")

    def test_bad_geometry_fails_with_detail(self):
        geometry = {"A": (True, "ok"), "B": (False, "XY offset=12 mm")}
        checks = rows(evaluate_readiness(ready_status(), ALL_POINTS, geometry, (True, ""), "robot"))
        self.assertEqual(checks["geometry"].state, "bad")
        self.assertIn("XY offset=12 mm", checks["geometry"].tooltip)

    def test_unavailable_start_pose_check_is_pending_not_ok(self):
        checks = rows(evaluate_readiness(ready_status(), ALL_POINTS, GOOD_GEOMETRY, None, "robot"))
        self.assertEqual(checks["start_pose"].state, "pending")

    def test_start_pose_failure_keeps_backend_detail_in_tooltip(self):
        checks = rows(evaluate_readiness(
            ready_status(), ALL_POINTS, GOOD_GEOMETRY, (False, "robot is not at a known start pose: 12.0°"), "robot"
        ))
        self.assertEqual(checks["start_pose"].state, "bad")
        self.assertIn("12.0°", checks["start_pose"].tooltip)

    def test_stale_joint_feedback_is_pending_from_structured_age(self):
        for age in (None, STATE_STALE_SEC + 0.1):
            with self.subTest(age=age):
                checks = rows(evaluate_readiness(
                    ready_status(joint_feedback_age=age), ALL_POINTS, GOOD_GEOMETRY,
                    (False, "any backend wording"), "robot",
                ))
                self.assertEqual(checks["start_pose"].state, "pending")
                self.assertEqual(checks["start_pose"].detail, "Thiếu phản hồi khớp")

    def test_non_numeric_feedback_age_is_treated_as_stale(self):
        checks = rows(evaluate_readiness(ready_status(joint_feedback_age="n/a"), ALL_POINTS, GOOD_GEOMETRY,
                                         (True, ""), "robot"))
        self.assertEqual(checks["start_pose"].state, "pending")

    def test_fresh_feedback_and_failed_check_is_bad_whatever_the_wording(self):
        checks = rows(evaluate_readiness(
            ready_status(joint_feedback_age=0.05), ALL_POINTS, GOOD_GEOMETRY,
            (False, "no fresh joint feedback; cannot verify the start pose"), "robot",
        ))
        self.assertEqual(checks["start_pose"].state, "bad")

    def test_module_does_not_match_backend_message_text(self):
        import inspect
        import kr810_gui.ui.readiness as readiness
        self.assertNotIn("no fresh joint feedback", inspect.getsource(readiness))

    def test_ok_summary_says_services_are_checked_at_start(self):
        checks = evaluate_readiness(ready_status(), ALL_POINTS, GOOD_GEOMETRY, (True, ""), "robot")
        self.assertIn("khi bắt đầu", summarize(checks)[1])

    def test_task_states(self):
        for state, expected in (("ERROR", "bad"), ("ABORTED", "bad"), ("ABORT_REQUESTED", "bad"),
                                ("STEP_2_DESCEND_A", "warn"), ("MQTT_WAIT_CONVOFF", "warn"),
                                ("IDLE", "ok"), ("DONE", "ok")):
            with self.subTest(state=state):
                checks = rows(evaluate_readiness(ready_status(process_state=state), ALL_POINTS, GOOD_GEOMETRY, (True, ""), "robot"))
                self.assertEqual(checks["task"].state, expected)

    def test_running_task_summary_never_says_start_is_possible(self):
        checks = evaluate_readiness(
            ready_status(process_state="STEP_3_MOVEJOINT_B_PRIME"), ALL_POINTS, GOOD_GEOMETRY, (True, ""), "robot"
        )
        state, text = summarize(checks)
        self.assertEqual(state, "busy")
        self.assertNotIn("Có thể bắt đầu", text)

    def test_running_task_takes_precedence_over_start_pose_failure(self):
        checks = evaluate_readiness(
            ready_status(process_state="STEP_2_DESCEND_A"), ALL_POINTS, GOOD_GEOMETRY,
            (False, "robot is not at a known start pose"), "robot",
        )
        self.assertEqual(summarize(checks)[0], "busy")

    def test_empty_status_does_not_crash_and_claims_nothing(self):
        checks = evaluate_readiness({}, {}, {}, None, "robot")
        self.assertTrue(all(c.state in {"pending", "bad"} for c in checks))
        self.assertNotEqual(summarize(checks)[0], "ok")


if __name__ == "__main__":
    unittest.main()
