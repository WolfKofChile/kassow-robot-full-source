"""Explicit process state machine (pure, no hardware)."""

import unittest

from kr810_gui.application.process_state import (
    PHASE_TRANSITIONS,
    ProcessPhase,
    ProcessStateTracker,
    phase_of,
    start_blocked,
    transition_allowed,
)


class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


class PhaseMappingTests(unittest.TestCase):
    def test_named_and_step_states_map_to_phases(self):
        self.assertIs(phase_of("IDLE"), ProcessPhase.IDLE)
        self.assertIs(phase_of("mqtt_wait_convoff"), ProcessPhase.WAITING_TRIGGER)
        self.assertIs(phase_of("MQTT_ROBOT_TASK"), ProcessPhase.PREFLIGHT)
        self.assertIs(phase_of("STARTING"), ProcessPhase.PREFLIGHT)
        self.assertIs(phase_of("STEP_2_DESCEND_A"), ProcessPhase.RUNNING)
        self.assertIs(phase_of("STEP_5_HOME"), ProcessPhase.RUNNING)
        self.assertIs(phase_of(""), ProcessPhase.IDLE)

    def test_every_phase_has_a_transition_row(self):
        self.assertEqual(set(PHASE_TRANSITIONS), set(ProcessPhase))
        for phase, targets in PHASE_TRANSITIONS.items():
            self.assertTrue(targets <= set(ProcessPhase), phase)

    def test_start_gate_blocks_until_reset(self):
        for state in ("ERROR", "ABORTED", "ABORT_REQUESTED"):
            self.assertTrue(start_blocked(state))
        for state in ("IDLE", "DONE", "MQTT_ROBOT_TASK"):
            self.assertFalse(start_blocked(state))

    def test_production_paths_are_allowed(self):
        manual = ["IDLE", "STARTING", "STEP_1_MOVEJOINT_A_PRIME", "STEP_2_DESCEND_A", "STEP_5_HOME", "DONE"]
        mqtt = ["DONE", "MQTT_WAIT_CONVOFF", "MQTT_ROBOT_TASK", "STARTING", "STEP_1_X", "DONE", "ERROR", "IDLE"]
        abort = ["IDLE", "STARTING", "STEP_3_X", "ABORT_REQUESTED", "ABORTED", "IDLE"]
        wait_abort = ["IDLE", "MQTT_WAIT_CONVOFF", "ABORTED", "IDLE"]
        preflight_fail = ["IDLE", "STARTING", "ERROR", "IDLE"]
        for path in (manual, mqtt, abort, wait_abort, preflight_fail):
            for current, new in zip(path, path[1:]):
                with self.subTest(path=path, transition=(current, new)):
                    self.assertTrue(transition_allowed(current, new))

    def test_illegal_transitions_are_rejected(self):
        for current, new in (
            ("IDLE", "STEP_1_X"),          # motion without preflight
            ("ERROR", "STARTING"),         # restart without RESET
            ("ABORTED", "MQTT_WAIT_CONVOFF"),
            ("ABORT_REQUESTED", "STEP_4_X"),  # abort is sticky
            ("MQTT_WAIT_CONVOFF", "STEP_1_X"),
            ("IDLE", "DONE"),
        ):
            with self.subTest(transition=(current, new)):
                self.assertFalse(transition_allowed(current, new))


class TrackerTests(unittest.TestCase):
    def test_rejected_transition_leaves_state_unchanged(self):
        tracker = ProcessStateTracker(Clock())
        result = tracker.set("STEP_1_X", "moving")
        self.assertFalse(result.applied)
        self.assertIn("rejected", result.reason)
        self.assertEqual(tracker.state, "IDLE")

    def test_cycle_clock_starts_at_preflight_and_freezes_at_terminal(self):
        clock = Clock()
        tracker = ProcessStateTracker(clock)
        tracker.set("STARTING")
        clock.now += 2.0
        tracker.set("STEP_1_X")
        clock.now += 3.0
        tracker.set("DONE")
        clock.now += 100.0
        self.assertAlmostEqual(tracker.snapshot()["process_elapsed_sec"], 5.0)

        # A new cycle from DONE restarts the clock (previously it kept counting).
        tracker.set("STARTING")
        clock.now += 1.0
        self.assertAlmostEqual(tracker.snapshot()["process_elapsed_sec"], 1.0)

    def test_waiting_for_trigger_does_not_count_as_cycle_time(self):
        clock = Clock()
        tracker = ProcessStateTracker(clock)
        tracker.set("MQTT_WAIT_CONVOFF")
        clock.now += 60.0
        self.assertEqual(tracker.snapshot()["process_elapsed_sec"], 0.0)
        tracker.set("MQTT_ROBOT_TASK")
        clock.now += 2.0
        self.assertAlmostEqual(tracker.snapshot()["process_elapsed_sec"], 2.0)

    def test_snapshot_reports_phase(self):
        tracker = ProcessStateTracker(Clock())
        tracker.set("MQTT_WAIT_CONVOFF", "armed")
        snapshot = tracker.snapshot()
        self.assertEqual(snapshot["process_phase"], "WAITING_TRIGGER")
        self.assertEqual(snapshot["process_step"], "armed")


if __name__ == "__main__":
    unittest.main()


class ResetTests(unittest.TestCase):
    def test_reset_bypasses_table_and_clears_clock(self):
        clock = Clock()
        tracker = ProcessStateTracker(clock)
        tracker.set("STARTING")
        tracker.set("STEP_2_X")
        self.assertFalse(tracker.set("IDLE").applied)  # table forbids RUNNING -> IDLE
        self.assertTrue(tracker.reset().applied)
        self.assertEqual(tracker.state, "IDLE")
        self.assertEqual(tracker.snapshot()["process_elapsed_sec"], 0.0)
