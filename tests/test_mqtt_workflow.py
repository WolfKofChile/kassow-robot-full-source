"""MQTT trigger/completion workflow state machine (pure, no broker)."""

import unittest

from kr810_gui.application.mqtt_workflow import (
    FLOW_TRANSITIONS,
    FlowState,
    MqttWorkflow,
)
from kr810_gui.mqtt.flow_config import default_flow_config, validate_flow_config


class Clock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


def armed(process="export", route=None, timeout=120.0):
    clock = Clock()
    workflow = MqttWorkflow(monotonic=clock, wall_time=lambda: 1793443377.0)
    ok, job = workflow.arm(process, route or default_flow_config(), {"speed": 10.0}, timeout)
    assert ok, job
    return workflow, clock, job


class MqttWorkflowTests(unittest.TestCase):
    def test_arm_creates_job_and_direction(self):
        workflow, _clock, job = armed("import")
        self.assertTrue(job.startswith("IMP_"))
        snapshot = workflow.snapshot()
        self.assertEqual(snapshot["mqtt_flow_state"], "WAIT_CONVOFF")
        self.assertTrue(snapshot["mqtt_flow_active"])
        decision = workflow.on_trigger(b"CONVOFF", False, None)
        self.assertTrue(decision.start)
        self.assertEqual(decision.robot_kwargs["direction"], "B_TO_A")

    def test_second_arm_is_refused_while_active(self):
        workflow, _clock, _job = armed()
        ok, reason = workflow.arm("import", default_flow_config(), {}, 10)
        self.assertFalse(ok)
        self.assertIn("already active", reason)

    def test_retained_trigger_never_starts(self):
        workflow, _clock, _job = armed()
        decision = workflow.on_trigger("CONVOFF", True, None)
        self.assertEqual(decision.action, "reject")
        self.assertEqual(workflow.state, FlowState.WAIT_TRIGGER)

    def test_other_payloads_and_unarmed_triggers_are_ignored(self):
        workflow = MqttWorkflow()
        self.assertEqual(workflow.on_trigger("CONVOFF", False, default_flow_config()).action, "ignore")
        workflow, _clock, _job = armed()
        self.assertEqual(workflow.on_trigger("CONVON", False, None).action, "ignore")
        self.assertEqual(workflow.state, FlowState.WAIT_TRIGGER)

    def test_duplicate_trigger_during_task_is_ignored(self):
        workflow, _clock, _job = armed()
        self.assertTrue(workflow.on_trigger("convoff\n", False, None).start)
        self.assertEqual(workflow.on_trigger("CONVOFF", False, None).action, "ignore")

    def test_success_publishes_completion_once(self):
        workflow, _clock, _job = armed()
        workflow.on_trigger("CONVOFF", False, None)
        decision = workflow.on_task_finished("Phase 1 Forward A -> B", True)
        self.assertEqual(decision.action, "publish_done")
        self.assertEqual((decision.route.done_topic, decision.route.done_payload), ("MASTER", "CONVON"))
        self.assertTrue(workflow.on_done_published(True))
        self.assertEqual(workflow.state, FlowState.DONE)
        self.assertEqual(workflow.on_task_finished("Phase 1 Forward A -> B", True).action, "none")
        stamps = workflow.timestamps()
        self.assertEqual(set(stamps), {"armed", "trigger_received", "task_finished", "done_published"})

    def test_failed_publish_and_failed_task_end_in_error(self):
        workflow, _clock, _job = armed()
        workflow.on_trigger("CONVOFF", False, None)
        workflow.on_task_finished("Phase 1 Forward A -> B", True)
        workflow.on_done_published(False)
        self.assertEqual(workflow.state, FlowState.ERROR)
        self.assertEqual(workflow.snapshot()["mqtt_flow_last_event"], "CONVON_PUBLISH_FAILED")

        workflow, _clock, _job = armed()
        workflow.on_trigger("CONVOFF", False, None)
        decision = workflow.on_task_finished("Phase 1 Forward A -> B", False, "STEP_2: rejected")
        self.assertEqual(decision.action, "failed")
        self.assertEqual(workflow.state, FlowState.ERROR)

    def test_unrelated_task_completion_is_ignored(self):
        workflow, _clock, _job = armed("export")
        workflow.on_trigger("CONVOFF", False, None)
        self.assertEqual(workflow.on_task_finished("HOME", True).action, "none")
        self.assertEqual(workflow.on_task_finished("Phase 1 Reverse B -> A", True).action, "none")
        self.assertEqual(workflow.state, FlowState.ROBOT_TASK)

    def test_timeout_only_applies_to_trigger_wait(self):
        workflow, clock, _job = armed(timeout=5.0)
        clock.now += 4.0
        self.assertEqual(workflow.expired(), "")
        clock.now += 2.0
        self.assertIn("timeout waiting for MASTER=CONVOFF", workflow.expired())

        workflow, clock, _job = armed(timeout=5.0)
        workflow.on_trigger("CONVOFF", False, None)
        clock.now += 600.0
        self.assertEqual(workflow.expired(), "")

    def test_cancel_reports_previous_state(self):
        workflow, _clock, _job = armed()
        process, previous = workflow.cancel("operator_abort")
        self.assertEqual((process, previous), ("export", FlowState.WAIT_TRIGGER))
        self.assertIsNone(workflow.cancel("again"))
        self.assertEqual(workflow.state, FlowState.ABORTED)

    def test_rearm_after_terminal_state(self):
        workflow, _clock, _job = armed()
        workflow.cancel("x")
        ok, _job = workflow.arm("import", default_flow_config(), {}, 10)
        self.assertTrue(ok)

    def test_armed_job_keeps_its_route_snapshot(self):
        custom = validate_flow_config(
            {"trigger_topic": "line2/in", "trigger_payload": "GO",
             "done_topic": "line2/out", "done_payload": "DONE"}
        )
        workflow, _clock, _job = armed(route=custom)
        # A different fallback route is irrelevant while a job is armed.
        self.assertTrue(workflow.on_trigger("go", False, default_flow_config()).start)

    def test_illegal_transition_raises(self):
        workflow = MqttWorkflow()
        with self.assertRaises(RuntimeError):
            workflow._transition(FlowState.DONE)
        self.assertEqual(set(FLOW_TRANSITIONS), set(FlowState))


if __name__ == "__main__":
    unittest.main()
