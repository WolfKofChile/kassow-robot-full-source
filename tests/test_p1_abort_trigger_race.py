"""P1 regression tests: ABORT / RESET racing a task start (MQTT trigger or GUI).

Finding: ABORT was a plain flag and ``_start_task_thread`` cleared it
unconditionally (to drop a stale abort of an earlier task). An ABORT or RESET
arriving *after* a start was accepted but *before* the task thread existed
was silently lost: the robot then ran a full pick-and-place cycle, and for an
MQTT job no completion was ever published.

Contract under test:

* a start is accepted at a point in time (GUI: entering the start call;
  MQTT: before the trigger is classified); an ABORT or RESET after that point
  refuses the start, so no task thread is created and no motion is submitted;
* an MQTT start refused this way leaves the job cancelled, the process state
  ABORTED (ABORT) or IDLE (RESET), and publishes no completion;
* while an EXPORT/IMPORT job is armed or running, no other task (``run_ab``,
  a GUI pick-and-place) may start;
* controls: without ABORT the trigger starts its task; an ABORT after the task
  started is still seen by the task.

The window is created deterministically: the designated starting thread parks
inside the public ``check_start_pose()`` (called after acceptance, before the
task thread is created); the test fails loudly if that hook is never reached.
All clients are fakes; nothing is published and no robot is reachable.
"""

import threading
import unittest

from kr810_gui.offline.sandbox import demo_task_kwargs
from kr810_gui.settings.motion import HOME_JOINTS_DEG
from tests.p1_fakes import HARNESS_TIMEOUT, HarnessApp, run_guarded, start_harness

POINT_A = [10.0, 10.0, 0.0, 80.0, 0.0, 80.0, 0.0]
POINT_B = [-10.0, 10.0, 0.0, 80.0, 0.0, 80.0, 0.0]


class ParkInStartPoseApp(HarnessApp):
    """Parks one designated thread inside ``check_start_pose`` (after acceptance)."""

    def __init__(self, **kwargs):
        self._park_thread = None
        self.gate_parked = threading.Event()
        self.gate_resume = threading.Event()
        self.published = []
        self.created_task_threads = []
        super().__init__(**kwargs)
        self.release_hooks.append(self.gate_resume.set)

    # Observation only: every task thread the core creates is recorded, also
    # after it finished (threading.enumerate() forgets finished threads).
    @property
    def _task_thread(self):
        return self.__dict__.get("_observed_task_thread")

    @_task_thread.setter
    def _task_thread(self, thread):
        if thread is not None:
            self.created_task_threads.append(thread)
        self.__dict__["_observed_task_thread"] = thread

    def check_start_pose(self, *args, **kwargs):
        if self._park_thread is not None and threading.current_thread() is self._park_thread:
            self._park_thread = None
            self.gate_parked.set()
            if not self.gate_resume.wait(HARNESS_TIMEOUT):
                raise AssertionError("harness: parked task start was never resumed")
        return super().check_start_pose(*args, **kwargs)

    def _mqtt_publish_topic(self, topic, payload, *args, **kwargs):
        if topic == self.mqtt_flow_config.done_topic:  # completion (CONVON) attempts only
            self.published.append((topic, payload))
        return False  # observed, never sent


class AbortTriggerRaceCase(unittest.TestCase):
    def setUp(self):
        self.app = start_harness(self, ParkInStartPoseApp)
        self.app.feed_fresh_joints(HOME_JOINTS_DEG)
        self.kord = self.app.fake_kord
        self.move_joint = self.app.fake_motion.move_joint_client
        self.errors = []

    # -- helpers -----------------------------------------------------------
    def arm_export(self):
        self.app.fake_transport.callbacks["on_connect"](0)  # as the Paho thread would
        self.assertTrue(self.app.start_mqtt_pick_place_process("export", **demo_task_kwargs()), "harness: arming")
        self.assertEqual(self.flow_state(), "WAIT_CONVOFF")

    def deliver_trigger(self):
        route = self.app.mqtt_flow_config
        self.app.fake_transport.deliver(route.trigger_topic, route.trigger_payload, False)

    def start_parked(self, target, name):
        """Run ``target`` on its own thread and park it after acceptance."""
        results = {}
        thread = threading.Thread(
            target=run_guarded(lambda: results.setdefault("value", target()), self.errors), name=name, daemon=True
        )
        self.app._park_thread = thread
        thread.start()
        if not self.app.gate_parked.wait(HARNESS_TIMEOUT):
            self.app.gate_resume.set()
            thread.join(HARNESS_TIMEOUT)
            self.fail("hook point not reached: the start path no longer calls check_start_pose after acceptance")
        return thread, results

    def resume(self, thread):
        self.app.gate_resume.set()
        thread.join(HARNESS_TIMEOUT)
        self.assertFalse(thread.is_alive(), "start thread did not finish")
        self.assertEqual(self.errors, [])

    def task_threads(self):
        """Task threads created so far (finished ones included)."""
        return list(self.app.created_task_threads)

    def join_tasks(self):
        alive = self.app.watcher.join("task-")
        self.assertEqual(alive, [], f"task threads did not finish: {alive}")

    def flow_state(self):
        return self.app.mqtt_workflow.snapshot()["mqtt_flow_state"]

    def process_state(self):
        return self.app.process_state.state

    def assert_no_task_and_no_completion(self):
        self.join_tasks()
        self.assertEqual(self.task_threads(), [], "a task thread was started after ABORT/RESET")
        self.assertEqual(self.move_joint.count(), 0, "motion was submitted after ABORT/RESET")
        self.assertEqual(self.app.published, [], "a completion was published")
        self.assertNotIn(self.flow_state(), ("ROBOT_TASK", "DONE"))


class TriggerStartRaces(AbortTriggerRaceCase):
    def test_1_gui_abort_during_trigger_start_refuses_the_task(self):
        self.arm_export()
        thread, _ = self.start_parked(self.deliver_trigger, "p1-paho-trigger")
        self.assertEqual(self.flow_state(), "ROBOT_TASK", "harness: trigger accepted before the park")
        self.app.request_abort()  # operator, Qt thread
        self.resume(thread)
        self.assert_no_task_and_no_completion()
        self.assertEqual(self.process_state(), "ABORTED")
        self.assertEqual(self.flow_state(), "ABORTED")

    def test_3_reset_during_trigger_start_refuses_the_task(self):
        self.arm_export()
        thread, _ = self.start_parked(self.deliver_trigger, "p1-paho-trigger")
        self.assertTrue(self.app.reset_task(), "RESET refused while nothing owns the robot")
        self.resume(thread)
        self.assert_no_task_and_no_completion()
        self.assertEqual(self.process_state(), "IDLE", "RESET result overwritten by the refused start")

    def test_4_control_trigger_without_abort_starts_its_task(self):
        self.arm_export()
        thread, _ = self.start_parked(self.deliver_trigger, "p1-paho-trigger")
        self.resume(thread)
        self.join_tasks()
        self.assertEqual(len(self.task_threads()), 1, "the trigger did not start its task")
        # Harness limitation (expected): no SystemState -> preflight stops it.
        self.assertEqual(self.app.process_state.snapshot()["process_step"], "PREFLIGHT_STATE")

    def test_5_control_abort_after_task_started_is_seen_by_the_task(self):
        self.app.feed_system_state(HOME_JOINTS_DEG)
        self.kord.hold = True  # the started task parks in its preflight KORD wait
        self.arm_export()
        self.deliver_trigger()
        self.assertTrue(self.kord.wait_until_parked(1), "harness: task did not reach preflight")
        self.app.request_abort()
        self.kord.is_live = False  # the released wait fails closed
        self.kord.release_all()
        self.join_tasks()
        self.assertEqual(len(self.task_threads()), 1)
        self.assertEqual(self.process_state(), "ABORTED")
        self.assertEqual(self.move_joint.count(), 0)
        self.assertEqual(self.app.published, [])


class ParkInAbortCancelApp(ParkInStartPoseApp):
    """Parks a designated ABORT inside its job cancel (after its generation change)."""

    def __init__(self, **kwargs):
        self._park_abort_thread = None
        self.abort_parked = threading.Event()
        self.abort_resume = threading.Event()
        super().__init__(**kwargs)
        self.release_hooks.insert(0, self.abort_resume.set)

    def cancel_mqtt_process(self, *args, **kwargs):
        if self._park_abort_thread is not None and threading.current_thread() is self._park_abort_thread:
            self._park_abort_thread = None
            self.abort_parked.set()
            if not self.abort_resume.wait(HARNESS_TIMEOUT):
                raise AssertionError("harness: parked ABORT was never resumed")
        return super().cancel_mqtt_process(*args, **kwargs)


class AbortStraddlingAcceptance(AbortTriggerRaceCase):
    """An ABORT that began before the trigger was accepted and ends after."""

    def setUp(self):
        self.app = start_harness(self, ParkInAbortCancelApp)
        self.app.feed_fresh_joints(HOME_JOINTS_DEG)
        self.kord = self.app.fake_kord
        self.move_joint = self.app.fake_motion.move_joint_client
        self.errors = []

    def test_8_job_cancelled_during_start_refuses_the_task(self):
        """Generation unchanged since acceptance, but the job is gone: refused."""
        self.arm_export()
        thread, _ = self.start_parked(self.deliver_trigger, "p1-paho-trigger")
        self.app.mqtt_workflow.cancel("ABORT whose generation change preceded acceptance")
        self.resume(thread)
        self.assert_no_task_and_no_completion()
        self.assertEqual(self.process_state(), "ABORTED")

    def test_9_abort_cancelling_after_the_task_started_is_still_seen(self):
        """ABORT changed the generation before acceptance; its job cancel lands
        after the task started. The task must still see the ABORT."""
        self.app.feed_system_state(HOME_JOINTS_DEG)
        self.kord.hold = True  # the started task parks in its preflight KORD wait
        self.arm_export()
        abort = threading.Thread(target=run_guarded(self.app.request_abort, self.errors), name="p1-abort", daemon=True)
        self.app._park_abort_thread = abort
        abort.start()
        self.assertTrue(self.app.abort_parked.wait(HARNESS_TIMEOUT), "hook point not reached: ABORT no longer cancels the job")
        self.deliver_trigger()  # accepted after the generation change: the start goes ahead
        self.assertTrue(self.kord.wait_until_parked(1), "harness: task did not reach preflight")
        self.app.abort_resume.set()
        abort.join(HARNESS_TIMEOUT)
        self.assertFalse(abort.is_alive())
        self.kord.is_live = False  # the released wait fails closed
        self.kord.release_all()
        self.join_tasks()
        self.assertEqual(self.errors, [])
        self.assertEqual(len(self.task_threads()), 1)
        self.assertEqual(self.process_state(), "ABORTED", "the task did not see the ABORT")
        self.assertEqual(self.move_joint.count(), 0)
        self.assertEqual(self.app.published, [])


class GuiStartRaces(AbortTriggerRaceCase):
    def start_phase1(self):
        return self.app.run_phase1_pick_place(**demo_task_kwargs())

    def test_2_abort_from_another_thread_during_gui_start_refuses_the_task(self):
        thread, results = self.start_parked(self.start_phase1, "p1-gui-start")
        self.app.request_abort()  # e.g. the MQTT "abort" command on the Paho thread
        self.resume(thread)
        self.assertIs(results.get("value"), False, "start reported success after ABORT")
        self.join_tasks()
        self.assertEqual(self.task_threads(), [])
        self.assertEqual(self.move_joint.count(), 0)

    def test_2d_reset_from_another_thread_during_gui_start_refuses_the_task(self):
        thread, results = self.start_parked(self.start_phase1, "p1-gui-start")
        self.assertTrue(self.app.reset_task())  # e.g. the MQTT "reset" command on the Paho thread
        self.resume(thread)
        self.assertIs(results.get("value"), False, "start reported success after RESET")
        self.join_tasks()
        self.assertEqual(self.task_threads(), [])
        self.assertEqual(self.process_state(), "IDLE")

    def test_2b_control_gui_start_without_abort_starts(self):
        thread, results = self.start_parked(self.start_phase1, "p1-gui-start")
        self.resume(thread)
        self.assertIs(results.get("value"), True)
        self.join_tasks()
        self.assertEqual(len(self.task_threads()), 1)

    def test_2c_abort_before_a_gui_start_does_not_block_it(self):
        self.app.request_abort()  # an earlier, finished ABORT is stale for a new start
        self.assertTrue(self.start_phase1())
        self.join_tasks()
        self.assertEqual(len(self.task_threads()), 1)


class NoOtherTaskWhileJobActive(AbortTriggerRaceCase):
    def test_6_run_ab_refused_while_job_armed(self):
        self.arm_export()
        self.kord.hold = True  # an accepted Run AB parks before its first MoveJoint
        self.assertFalse(self.app.run_ab(POINT_A, POINT_B, 10, 1, False), "Run AB started while EXPORT is armed")
        self.assertEqual(self.task_threads(), [])
        self.app.request_abort()
        self.assertTrue(self.app.reset_task())
        self.assertTrue(self.app.run_ab(POINT_A, POINT_B, 10, 1, False), "counterfactual: Run AB after the job")
        self.assertTrue(self.kord.wait_until_parked(1), "harness: Run AB did not reach its KORD wait")
        self.app.request_abort()
        self.kord.is_live = False  # the parked move fails closed: nothing is submitted
        self.kord.release_all()
        self.join_tasks()
        self.assertEqual(self.move_joint.count(), 0)

    def test_7_gui_start_cannot_take_the_robot_from_a_triggered_job(self):
        self.arm_export()
        thread, _ = self.start_parked(self.deliver_trigger, "p1-paho-trigger")
        self.assertEqual(self.flow_state(), "ROBOT_TASK")
        self.assertFalse(
            self.app.run_phase1_pick_place(**demo_task_kwargs()), "GUI task started while the MQTT job owns the cell"
        )
        self.assertEqual(self.task_threads(), [])
        self.resume(thread)
        self.join_tasks()
        self.assertEqual(len(self.task_threads()), 1, "the triggered job's own task must still start")


if __name__ == "__main__":
    unittest.main()
