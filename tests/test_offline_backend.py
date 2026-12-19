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


class FakeReconfigurableTransport:
    """Stands in for MqttTransport: records reconfigure calls, never opens a socket."""

    def __init__(self, host="old", port=1):
        self.host, self.port = host, port
        self.client = object()
        self.reconfigured = []
        self.last_error = ""

    def reconfigure(self, host, port):
        self.reconfigured.append((host, port))
        self.host, self.port = host, port
        return True

    def stop(self):
        pass

    def publish(self, topic, payload, *, qos=None, retain=False):
        return True

    def set_subscriptions(self, subscriptions):
        return True


class BrokerChangeTests(OfflineBackendTestCase):
    def _real_core(self):
        """Run RobotApplication's own set_mqtt_broker on the backend with a fake transport."""
        from kr810_gui.application.core import RobotApplication
        from kr810_gui.runtime.mqtt_broker_config import MqttBrokerRepository

        self.backend.mqtt_transport = FakeReconfigurableTransport()
        self.backend.mqtt_broker_repository = MqttBrokerRepository(Path(self._tmp.name) / "mqtt_broker.json")
        return lambda host, port: RobotApplication.set_mqtt_broker(self.backend, host, port)

    def test_broker_change_is_refused_offline(self):
        ok, message = self.backend.set_mqtt_broker("10.0.0.1", 1883)
        self.assertFalse(ok)
        self.assertIn("offline", message)
        self.assertTrue(self.backend.mqtt_connected)
        status = self.backend._status_dict()
        self.assertEqual((status["mqtt_host"], status["mqtt_port"]), ("loopback", 0))

    def test_core_change_saves_and_reconnects(self):
        set_broker = self._real_core()
        ok, message = set_broker(" 10.60.227.155 ", "1883")
        self.assertTrue(ok, message)
        self.assertEqual(self.backend.mqtt_transport.reconfigured, [("10.60.227.155", 1883)])
        self.assertEqual(self.backend.mqtt_broker_repository.load("x", 1), ("10.60.227.155", 1883))
        self.assertFalse(self.backend.mqtt_connected)
        status = self.backend._status_dict()
        self.assertEqual((status["mqtt_host"], status["mqtt_port"]), ("10.60.227.155", 1883))

    def test_core_change_refused_on_invalid_input(self):
        set_broker = self._real_core()
        ok, _ = set_broker("bad host", 1883)
        self.assertFalse(ok)
        self.assertEqual(self.backend.mqtt_transport.reconfigured, [])
        self.assertFalse(self.backend.mqtt_broker_repository.path.exists())

    def test_core_change_refused_while_process_armed(self):
        set_broker = self._real_core()
        self.backend.set_app_enabled(True)
        self.assertTrue(self.backend.start_mqtt_pick_place_process("export", **demo_task_kwargs()))
        ok, _ = set_broker("10.0.0.1", 1883)
        self.assertFalse(ok)
        self.assertEqual(self.backend.mqtt_transport.reconfigured, [])
        self.assertFalse(self.backend.mqtt_broker_repository.path.exists())

    def test_saved_broker_is_applied_before_start(self):
        from kr810_gui.runtime.mqtt_broker_config import MqttBrokerRepository

        repo = MqttBrokerRepository(Path(self._tmp.name) / "mqtt_broker.json")
        repo.save("10.60.227.155", 1883)
        self.backend.mqtt_broker_repository = repo
        transport = FakeReconfigurableTransport(host="localhost", port=1883)
        self.backend._apply_saved_mqtt_broker(transport)
        self.assertEqual((transport.host, transport.port), ("10.60.227.155", 1883))
        self.assertEqual(transport.reconfigured, [])     # only set, start() connects later


class MqttTestSendTests(OfflineBackendTestCase):
    def test_send_reaches_broker_non_retained_and_moves_conveyor(self):
        self.backend.cell.conveyor_running = False
        ok, message = self.backend.mqtt_test_publish("MASTER", "CONVON")
        self.assertTrue(ok, message)
        self.assertEqual(message, "MASTER = CONVON")
        last = self.backend.broker.messages("MASTER")[-1]
        self.assertEqual((last[1], last[3], last[4]), ("kr810_app", b"CONVON", False))
        self.assertTrue(wait_until(lambda: self.backend.cell.conveyor_running, 2.0))
        self.assertIn("MQTT test send: MASTER = CONVON", self.gui.text())

    def test_test_send_uses_qos0_so_it_is_never_redelivered_later(self):
        calls = []
        publish = self.backend.mqtt_transport.publish

        def spy(topic, payload, *, qos=None, retain=False):
            calls.append((topic, payload, qos, retain))
            return publish(topic, payload, qos=qos, retain=retain)

        self.backend.mqtt_transport.publish = spy
        self.assertTrue(self.backend.mqtt_test_publish("MASTER", "CONVOFF")[0])
        self.assertEqual(calls, [("MASTER", "CONVOFF", 0, False)])

    def test_trigger_payload_while_idle_does_not_move_robot(self):
        ok, _ = self.backend.mqtt_test_publish("MASTER", "CONVOFF")
        time.sleep(0.3)
        self.assertTrue(ok)
        self.assertEqual(self.backend.robot.motion_log, [])
        self.assertEqual(self.state(), "IDLE")

    def test_refused_while_armed(self):
        self.backend.set_app_enabled(True)
        self.assertTrue(self.backend.start_mqtt_pick_place_process("export", **demo_task_kwargs()))
        before = len(self.backend.broker.messages("MASTER"))
        ok, _ = self.backend.mqtt_test_publish("MASTER", "CONVOFF")
        time.sleep(0.3)
        self.assertFalse(ok)
        self.assertEqual(len(self.backend.broker.messages("MASTER")), before)
        self.assertEqual(self.state(), "MQTT_WAIT_CONVOFF")
        self.assertEqual(self.backend.robot.motion_log, [])

    def test_refused_during_run_startup(self):
        self.backend.processes._running = True
        try:
            self.assertFalse(self.backend.mqtt_test_publish("MASTER", "CONVON")[0])
        finally:
            self.backend.processes._running = False
        self.assertEqual(self.backend.broker.messages("MASTER"), [])

    def test_invalid_topic_or_payload_is_refused(self):
        for topic, payload in [
            ("", "X"),
            ("a/+", "X"),
            ("a b", "X"),
            ("warehouse/robot/command", "abort"),
            ("MASTER", ""),
            ("MASTER", "x" * 129),
            ("MASTER", "a\nb"),
        ]:
            with self.subTest(topic=topic, payload=payload):
                self.assertFalse(self.backend.mqtt_test_publish(topic, payload)[0])
        sent = [m for m in self.backend.broker.messages() if m[1] == "kr810_app" and m[3] in (b"X", b"abort")]
        self.assertEqual(sent, [])

    def test_refused_when_disconnected(self):
        self.backend.mqtt_connected = False
        ok, message = self.backend.mqtt_test_publish("MASTER", "CONVON")
        self.assertFalse(ok)
        self.assertIn("broker", message)
        self.assertEqual(self.backend.broker.messages("MASTER"), [])
