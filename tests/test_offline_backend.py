"""End-to-end tests of the production application core on the simulated cell.

These tests run the real RobotApplication logic (gates, preflight,
PickPlaceTask, MotionController arrival checks, gripper pulses, MQTT workflow)
against kr810_gui.simulation. No ROS, KORD, robot, broker or real runtime
file is used; the MQTT route repository points at a temporary file.
"""

import tempfile
import threading
import time
import unittest
from pathlib import Path

from kr810_gui.runtime.mqtt_flow_config import MqttFlowConfigRepository
from kr810_gui.settings.motion import HOME_JOINTS_DEG
from kr810_gui.offline.backend import OfflineBackend
from kr810_gui.offline.sandbox import demo_task_kwargs


class Signal:
    def __init__(self, sink=None):
        self.sink = sink

    def emit(self, value):
        if self.sink is not None:
            self.sink(value)


class FakeGui:
    def __init__(self):
        self.logs = []
        self.statuses = []
        self._lock = threading.Lock()
        self.log_signal = Signal(self._log)
        self.status_signal = Signal(self.statuses.append)
        self.completed_signal = Signal()
        self.joint_update_signal = Signal()
        self.remote_command_signal = Signal()

    def _log(self, text):
        with self._lock:
            self.logs.append(text)

    def get_speed(self):
        return 30.0

    def text(self):
        with self._lock:
            return "\n".join(self.logs)


def wait_until(predicate, timeout=30.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return predicate()


class OfflineBackendTestCase(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        repo = MqttFlowConfigRepository(Path(self._tmp.name) / "mqtt_flow.json")
        self.backend = OfflineBackend(
            time_scale=50.0, joint_noise_deg=0.0, tcp_noise_mm=0.0, mqtt_flow_repository=repo
        )
        self.gui = FakeGui()
        self.backend.set_gui(self.gui)
        self.assertTrue(wait_until(lambda: self.backend.kord_feedback_live(), 5.0))
        self.assertTrue(wait_until(lambda: self.backend.has_fresh_state(), 5.0))

    def tearDown(self):
        self.backend.shutdown()
        self._tmp.cleanup()

    def wait_task(self, timeout=30.0):
        self.assertTrue(wait_until(lambda: not self.backend._task_thread_active(), timeout))

    def state(self):
        return self.backend._process_snapshot()["process_state"]

    def master_messages(self):
        return [(m[1], m[3]) for m in self.backend.broker.messages("MASTER")]


class GateTests(OfflineBackendTestCase):
    def test_app_enable_gate_blocks_every_motion_entry(self):
        self.assertFalse(self.backend.run_phase1_pick_place(**demo_task_kwargs()))
        self.assertFalse(self.backend.start_mqtt_pick_place_process("export", **demo_task_kwargs()))
        self.backend.jog_joint(0, 10.0)
        self.assertIsNone(self.backend.jog_joint_id)
        self.assertEqual(self.backend.robot.motion_log, [])

    def test_invalid_geometry_is_rejected_before_any_motion(self):
        self.backend.set_app_enabled(True)
        kwargs = demo_task_kwargs()
        kwargs["point_a_prime_tcp"] = {"pos": [520.0, -250.0, 300.0], "rot": [180.0, 0.0, 0.0]}
        self.assertFalse(self.backend.run_phase1_pick_place(**kwargs))
        self.assertIn("not vertically above", self.gui.text())
        self.assertEqual(self.backend.robot.motion_log, [])


class CycleTests(OfflineBackendTestCase):
    def test_forward_cycle_executes_hybrid_sequence_and_ends_at_home(self):
        self.backend.set_app_enabled(True)
        self.assertTrue(self.backend.run_phase1_pick_place(**demo_task_kwargs(), direction="A_TO_B"))
        self.wait_task()
        self.assertEqual(self.state(), "DONE")
        kinds = [entry[0] for entry in self.backend.robot.motion_log]
        self.assertEqual(
            kinds,
            ["move_joint", "move_linear", "move_linear", "move_joint",
             "move_linear", "move_linear", "move_joint"],
        )
        points = demo_task_kwargs()
        self.assertEqual(self.backend.robot.motion_log[0][1], tuple(points["point_a_prime"]))
        self.assertEqual(self.backend.robot.motion_log[3][1], tuple(points["point_b_prime"]))
        self.assertEqual(self.backend.robot.motion_log[-1][1], tuple(float(v) for v in HOME_JOINTS_DEG))
        # grip then release on the existing outputs, both back to 0
        self.assertEqual(self.backend.robot.outputs, {1: 0, 2: 0})
        self.assertFalse(self.backend.robot.gripper_closed)
        # manual cycle reports on <prefix>/completed, never on MASTER
        self.assertEqual(self.master_messages(), [])

    def test_reverse_cycle_visits_b_first(self):
        self.backend.set_app_enabled(True)
        self.assertTrue(self.backend.run_phase1_pick_place(**demo_task_kwargs(), direction="B_TO_A"))
        self.wait_task()
        self.assertEqual(self.state(), "DONE")
        self.assertEqual(self.backend.robot.motion_log[0][1], tuple(demo_task_kwargs()["point_b_prime"]))

    def test_controller_rejection_stops_at_first_failed_step(self):
        self.backend.set_app_enabled(True)
        self.backend.robot.reject_next_motion = True
        self.assertTrue(self.backend.run_phase1_pick_place(**demo_task_kwargs()))
        self.wait_task()
        snapshot = self.backend._process_snapshot()
        self.assertEqual(snapshot["process_state"], "ERROR")
        self.assertIn("controller rejected MoveJoint", snapshot["process_error"])
        self.assertEqual(len(self.backend.robot.motion_log), 1)
        # ERROR blocks a new start until RESET
        self.assertFalse(self.backend.run_phase1_pick_place(**demo_task_kwargs()))
        self.assertTrue(self.backend.reset_task())
        self.assertEqual(self.state(), "IDLE")

    def test_preflight_requires_direct_kord(self):
        self.backend.set_app_enabled(True)
        self.backend.sim_kord.dropout = True
        self.assertTrue(self.backend.run_phase1_pick_place(**demo_task_kwargs()))
        self.wait_task(timeout=15.0)
        snapshot = self.backend._process_snapshot()
        self.assertEqual(snapshot["process_state"], "ERROR")
        self.assertEqual(snapshot["process_step"], "PREFLIGHT_KORD")
        self.assertEqual(self.backend.robot.motion_log, [])

    def test_abort_blocks_next_steps_and_manual_home_cannot_unblock(self):
        self.backend.set_app_enabled(True)
        self.backend.robot.time_scale = 1.0  # keep the first MoveJoint running
        self.assertTrue(self.backend.run_phase1_pick_place(**demo_task_kwargs()))
        self.assertTrue(wait_until(lambda: self.backend.robot.busy(), 5.0))
        self.backend.request_abort()
        self.assertFalse(self.backend.home(10.0))  # rejected, abort preserved
        self.assertTrue(self.backend._task_abort.is_set())
        self.wait_task(timeout=30.0)
        self.assertEqual(self.state(), "ABORTED")
        self.assertEqual(len(self.backend.robot.motion_log), 1)


class MqttFlowTests(OfflineBackendTestCase):
    def test_export_flow_trigger_robot_completion(self):
        self.backend.set_app_enabled(True)
        self.assertTrue(self.backend.mqtt_connected)
        self.assertTrue(self.backend.start_mqtt_pick_place_process("export", **demo_task_kwargs()))
        self.assertEqual(self.state(), "MQTT_WAIT_CONVOFF")
        self.backend.simulate_trigger()
        self.assertTrue(wait_until(lambda: self.backend.mqtt_workflow.snapshot()["mqtt_flow_state"] == "DONE"))
        self.assertEqual(self.state(), "DONE")
        self.assertEqual(self.master_messages(), [("sim_cell", b"CONVOFF"), ("kr810_app", b"CONVON")])
        self.assertTrue(wait_until(lambda: self.backend.cell.conveyor_running, 2.0))

    def test_auto_cell_trigger(self):
        self.backend.cell.auto = True
        self.backend.cell.trigger_delay_sec = 0.05
        self.backend.set_app_enabled(True)
        self.assertTrue(self.backend.start_mqtt_pick_place_process("import", **demo_task_kwargs()))
        self.assertTrue(wait_until(lambda: self.backend.mqtt_workflow.snapshot()["mqtt_flow_state"] == "DONE"))
        self.assertEqual(self.backend.robot.motion_log[0][1], tuple(demo_task_kwargs()["point_b_prime"]))

    def test_retained_trigger_never_starts_the_robot(self):
        self.backend.set_app_enabled(True)
        self.assertTrue(self.backend.start_mqtt_pick_place_process("export", **demo_task_kwargs()))
        self.backend._mqtt_raw_message("MASTER", b"CONVOFF", True)
        time.sleep(0.3)
        self.assertEqual(self.backend.robot.motion_log, [])
        self.assertEqual(self.state(), "MQTT_WAIT_CONVOFF")
        self.assertIn("retained message", self.gui.text())

    def test_trigger_without_armed_process_is_ignored(self):
        self.backend.set_app_enabled(True)
        self.backend.simulate_trigger()
        time.sleep(0.3)
        self.assertEqual(self.backend.robot.motion_log, [])
        self.assertIn("no EXPORT/IMPORT is armed", self.gui.text())

    def test_abort_while_waiting_closes_the_process(self):
        self.backend.set_app_enabled(True)
        self.assertTrue(self.backend.start_mqtt_pick_place_process("export", **demo_task_kwargs()))
        self.backend.request_abort()
        self.assertEqual(self.state(), "ABORTED")
        self.backend.simulate_trigger()
        time.sleep(0.3)
        self.assertEqual(self.backend.robot.motion_log, [])
        self.assertTrue(self.backend.reset_task())
        self.assertEqual(self.state(), "IDLE")

    def test_reset_cancels_an_armed_wait(self):
        self.backend.set_app_enabled(True)
        self.assertTrue(self.backend.start_mqtt_pick_place_process("export", **demo_task_kwargs()))
        self.assertTrue(self.backend.reset_task())
        self.assertFalse(self.backend.mqtt_workflow.is_active())
        self.backend.simulate_trigger()
        time.sleep(0.3)
        self.assertEqual(self.backend.robot.motion_log, [])

    def test_failed_cycle_never_publishes_completion(self):
        self.backend.set_app_enabled(True)
        self.backend.robot.reject_next_motion = True
        self.assertTrue(self.backend.start_mqtt_pick_place_process("export", **demo_task_kwargs()))
        self.backend.simulate_trigger()
        self.assertTrue(wait_until(lambda: self.backend.mqtt_workflow.snapshot()["mqtt_flow_state"] == "ERROR"))
        self.wait_task()
        self.assertEqual(self.master_messages(), [("sim_cell", b"CONVOFF")])

    def test_custom_route_is_used_end_to_end(self):
        ok, _msg = self.backend.set_mqtt_flow_config(
            {"trigger_topic": "line2/in", "trigger_payload": "GO",
             "done_topic": "line2/out", "done_payload": "FINISHED"}
        )
        self.assertTrue(ok)
        self.backend.set_app_enabled(True)
        self.assertTrue(self.backend.start_mqtt_pick_place_process("export", **demo_task_kwargs()))
        self.backend.simulate_trigger()
        self.assertTrue(wait_until(lambda: self.backend.mqtt_workflow.snapshot()["mqtt_flow_state"] == "DONE"))
        self.assertEqual(
            [(m[2], m[3]) for m in self.backend.broker.messages() if m[2].startswith("line2/")],
            [("line2/in", b"GO"), ("line2/out", b"FINISHED")],
        )


if __name__ == "__main__":
    unittest.main()


class RobustnessTests(OfflineBackendTestCase):
    def test_manual_start_is_refused_while_mqtt_job_is_armed(self):
        self.backend.set_app_enabled(True)
        self.assertTrue(self.backend.start_mqtt_pick_place_process("export", **demo_task_kwargs()))
        self.assertFalse(self.backend.run_phase1_pick_place(**demo_task_kwargs()))
        self.assertIn("EXPORT/IMPORT is armed", self.gui.text())
        self.assertEqual(self.backend.robot.motion_log, [])
        # the trigger path itself still starts the job
        self.backend.simulate_trigger()
        self.assertTrue(wait_until(lambda: self.backend.mqtt_workflow.snapshot()["mqtt_flow_state"] == "DONE"))

    def test_unexpected_worker_exception_ends_in_error_and_reset_recovers(self):
        self.backend.set_app_enabled(True)

        def boom(_request):
            raise RuntimeError("simulated driver crash")

        self.backend.ros_motion.move_joint_client._handler = boom
        self.assertTrue(self.backend.run_phase1_pick_place(**demo_task_kwargs()))
        self.wait_task()
        snapshot = self.backend._process_snapshot()
        self.assertEqual(snapshot["process_state"], "ERROR")
        self.assertIn("simulated driver crash", snapshot["process_error"])
        self.assertFalse(self.backend.motion_busy)
        self.assertTrue(self.backend.reset_task())
        self.assertEqual(self.state(), "IDLE")

    def test_reset_recovers_from_any_stuck_phase_when_idle(self):
        tracker = self.backend.process_state
        for path in (["STARTING", "STEP_3_X"], ["STARTING", "ABORT_REQUESTED"]):
            tracker.reset()
            for state in path:
                self.assertTrue(tracker.set(state).applied)
            self.assertTrue(self.backend.reset_task())
            self.assertEqual(self.state(), "IDLE")
