import unittest

from kr810_gui.ui.progress import StepClock, cycle_progress, describe_process_error, step_index


def states(rows):
    return [row.state for row in rows]


class StepIndexTests(unittest.TestCase):
    def test_known_states(self):
        cases = {
            "STARTING": 0, "MQTT_ROBOT_TASK": 0, "PREFLIGHT_KORD": 0,
            "STEP_1_MOVEJOINT_A_PRIME": 1, "STEP_2_DESCEND_A": 2, "STEP_3_MOVEJOINT_B_PRIME": 3,
            "STEP_4_RELEASE_B": 4, "STEP_5_HOME": 5,
            "IDLE": None, "DONE": None, "INTERNAL": None, "": None, None: None,
        }
        for state, expected in cases.items():
            with self.subTest(state=state):
                self.assertEqual(step_index(state), expected)


class CycleProgressTests(unittest.TestCase):
    def test_idle_has_six_pending_rows(self):
        rows = cycle_progress({"process_state": "IDLE"})
        self.assertEqual(len(rows), 6)
        self.assertEqual(states(rows), ["pending"] * 6)
        self.assertEqual(rows[1].title, "MoveJoint → A'")

    def test_running_step_marks_previous_done(self):
        rows = cycle_progress({"process_state": "STEP_2_DESCEND_A", "process_step": "2/5 MoveLinear"})
        self.assertEqual(states(rows), ["ok", "ok", "busy", "pending", "pending", "pending"])
        self.assertIn("xuống", rows[2].detail)

    def test_titles_follow_the_running_direction_not_the_hint(self):
        rows = cycle_progress({"process_state": "STEP_1_MOVEJOINT_B_PRIME"}, direction_hint="A_TO_B")
        self.assertEqual(rows[1].title, "MoveJoint → B'")
        self.assertEqual(rows[2].title, "Gắp tại B")
        self.assertEqual(rows[4].title, "Thả tại A")
        rows = cycle_progress({"process_state": "STEP_3_MOVEJOINT_A_PRIME"})
        self.assertEqual(rows[3].title, "MoveJoint B' → A'")

    def test_done_marks_everything_ok(self):
        self.assertEqual(states(cycle_progress({"process_state": "DONE"})), ["ok"] * 6)

    def test_abort_marks_the_failed_step(self):
        rows = cycle_progress({"process_state": "ABORTED", "process_step": "STEP_2_DESCEND_A",
                               "process_error": "task aborted"})
        self.assertEqual(states(rows), ["ok", "ok", "bad", "pending", "pending", "pending"])

    def test_preflight_failure_marks_preflight_only(self):
        rows = cycle_progress({"process_state": "ERROR", "process_step": "PREFLIGHT_KORD"})
        self.assertEqual(states(rows), ["bad"] + ["pending"] * 5)

    def test_abort_requested_keeps_last_known_step_as_warning(self):
        rows = cycle_progress({"process_state": "ABORT_REQUESTED"}, last_index=3)
        self.assertEqual(states(rows), ["ok", "ok", "ok", "warn", "pending", "pending"])

    def test_unknown_failure_step_does_not_invent_progress(self):
        rows = cycle_progress({"process_state": "ERROR", "process_step": "INTERNAL"})
        self.assertEqual(states(rows), ["pending"] * 6)

    def test_empty_status(self):
        self.assertEqual(states(cycle_progress({})), ["pending"] * 6)


class CompletionPublishTests(unittest.TestCase):
    FAILED = {"process_state": "ERROR", "process_step": "EXPORT robot completed",
              "process_error": "Robot completed but CONVON publish failed",
              "mqtt_flow_process": "export", "mqtt_flow_state": "ERROR",
              "mqtt_flow_last_event": "CONVON_PUBLISH_FAILED"}

    def test_robot_completed_but_publish_failed_keeps_motion_steps_done(self):
        rows = cycle_progress(self.FAILED, mqtt_cycle=True)
        self.assertEqual(states(rows), ["ok"] * 6 + ["bad"])
        self.assertEqual(rows[6].index, 6)
        self.assertIn("hoàn tất", rows[6].title)

    def test_mqtt_cycle_shows_completion_row_states(self):
        running = cycle_progress({"process_state": "STEP_3_MOVEJOINT_B_PRIME", "mqtt_flow_process": "export",
                                  "mqtt_flow_state": "ROBOT_TASK"}, mqtt_cycle=True)
        self.assertEqual(states(running)[6], "pending")
        done = cycle_progress({"process_state": "DONE", "mqtt_flow_process": "export", "mqtt_flow_state": "DONE"},
                              mqtt_cycle=True)
        self.assertEqual(states(done), ["ok"] * 7)

    def test_robot_only_cycle_has_six_rows(self):
        self.assertEqual(len(cycle_progress({"process_state": "DONE", "mqtt_flow_process": ""})), 6)

    def test_stale_publish_failure_does_not_mark_a_manual_fault_as_completed(self):
        manual_fault = dict(self.FAILED, process_step="STEP_3_MOVEJOINT_B_PRIME", process_error="arrival timeout")
        rows = cycle_progress(manual_fault, mqtt_cycle=False)
        self.assertEqual(states(rows), ["ok", "ok", "ok", "bad", "pending", "pending"])

    def test_completion_row_hidden_for_robot_only_cycle_even_with_stale_mqtt_fields(self):
        stale = {"process_state": "DONE", "mqtt_flow_process": "export", "mqtt_flow_state": "DONE"}
        self.assertEqual(len(cycle_progress(stale, mqtt_cycle=False)), 6)

    def test_failed_publish_headline(self):
        headline, raw = describe_process_error("ERROR", "EXPORT robot completed",
                                               "Robot completed but CONVON publish failed",
                                               flow_event="CONVON_PUBLISH_FAILED")
        self.assertIn("Robot đã hoàn tất", headline)
        self.assertIn("MQTT", headline)
        self.assertIn("publish failed", raw)


class ErrorTextTests(unittest.TestCase):
    def test_operator_abort_is_vietnamese_and_keeps_raw(self):
        headline, raw = describe_process_error("ABORTED", "STEP_2_DESCEND_A", "task aborted")
        self.assertIn("DỪNG TÁC VỤ", headline)
        self.assertIn("STEP_2_DESCEND_A", raw)
        self.assertIn("task aborted", raw)

    def test_preflight_kord_failure(self):
        headline, _raw = describe_process_error("ERROR", "PREFLIGHT_KORD", "direct KORD feedback unavailable")
        self.assertIn("KORD", headline)
        self.assertIn("Preflight", headline)

    def test_step_failure_names_the_step(self):
        headline, _raw = describe_process_error("ERROR", "STEP_3_MOVEJOINT_B_PRIME", "arrival timeout")
        self.assertIn("bước 3/5", headline)

    def test_unknown_error_shows_backend_text(self):
        headline, _raw = describe_process_error("ERROR", "", "something odd")
        self.assertIn("something odd", headline)


class StepClockTests(unittest.TestCase):
    def test_measures_each_step_and_resets_on_new_cycle(self):
        clock = StepClock()
        clock.update(0, 10.0)
        clock.update(1, 11.5)
        clock.update(1, 12.0)
        clock.update(2, 14.0)
        self.assertAlmostEqual(clock.durations(14.5)[0], 1.5)
        self.assertAlmostEqual(clock.durations(14.5)[1], 2.5)
        self.assertAlmostEqual(clock.durations(14.5)[2], 0.5)
        clock.update(0, 20.0)
        self.assertEqual(set(clock.durations(20.0)), {0})

    def test_freezes_on_terminal(self):
        clock = StepClock()
        clock.update(1, 0.0)
        clock.stop(3.0)
        self.assertAlmostEqual(clock.durations(99.0)[1], 3.0)


if __name__ == "__main__":
    unittest.main()
