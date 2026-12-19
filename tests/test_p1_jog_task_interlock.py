"""P1 regression tests: Jog / task / manual-command arbitration (audit finding J3).

Terms (existing architecture, no new control path):

* **task_active** - a sequence task thread (``run_phase1_pick_place``,
  ``run_ab``) is alive: preflight, motion steps, gripper steps and the gaps
  between them;
* **motion_busy** - one MoveJoint/MoveLinear is executing inside
  ``MotionController``; it is released between task steps;
* **manual command** - a manual worker (``move_point``, ``gripper_open/close``
  ...) started through ``_begin_manual_command``;
* **jog active** - the operator holds a jog button (observable: the jog
  keep-alive is accepted and the next timer tick publishes non-zero).

Contract (J3): at most one of {jog, task, manual command} owns the robot
command interface. A request conflicting with the current owner is rejected
at acceptance time, and nothing is submitted for it. ``motion_busy`` alone is
not the owner: task_active spans the gaps where motion_busy is false.

Approved extensions (decisions D-1..D-6):

* a conflicting request is rejected, never auto-resolved (no auto-stop);
* two concurrent task starts (GUI + MQTT trigger) accept exactly one;
* a manual command rejected by the interlock never clears a running
  command's ABORT;
* RESET is refused while a manual command owns the robot;
* tasks and manual commands are refused while a J2 jog stop is pending;
* while an EXPORT/IMPORT job is armed or running, jog and manual commands
  are refused; arming is refused while a jog or command is active;
* ``_command_lock`` is a plain lock; the only locks taken under it are
  ``_jog_lock`` and the MQTT workflow's internal lock (arming / is_active),
  both leaves; ``_command_conflict`` is only called while it is held (static
  AST checks - calls into ``self.mqtt_workflow`` are not followed);
* manual commands claim before ``_begin_manual_command`` and release right
  after their robot command, before any logging or MQTT publish; a claim is
  released if its thread cannot be started; a late release never frees a
  newer owner.

Each rejection test is paired with a counterfactual in the same test: once
the conflicting owner is gone, the same request is accepted. This proves the
rejection came from the interlock and not from an unrelated gate. Positive
controls show every request is accepted when the cell is idle.

Windows are created deterministically: ``FakeKord.hold`` parks a worker in
its KORD feedback wait (task preflight, or a MoveJoint before the motion
lock), and ``ControlledClock.park_next_sleep`` parks a worker inside a motion
or gripper wait loop. No real sleep decides any result. All service clients
are fakes; a task accepted by a control is parked or fails at its own
preflight, and every worker is joined in cleanup. Tests named
``..._REPRODUCES_J3`` are expected to fail until J3 is fixed.
"""

import ast
import threading
import unittest
from pathlib import Path
from unittest import mock

import kr810_gui.application.core as core_module
from kr810_gui.offline.sandbox import demo_task_kwargs
from kr810_gui.settings.gripper import GRIP_OUTPUT_INDEX
from kr810_gui.settings.motion import HOME_JOINTS_DEG
from tests.p1_fakes import (
    HARNESS_TIMEOUT,
    HarnessApp,
    completed_future,
    nonzero,
    press_jog,
    run_guarded,
    start_harness,
)

CORE_PATH = Path(__file__).resolve().parents[1] / "kr810_gui" / "application" / "core.py"
# Bound only: lets a correctly serialised start wait behind a parked one.
SERIAL_GRACE_SEC = 0.5

POINT_A = [10.0, 10.0, 0.0, 80.0, 0.0, 80.0, 0.0]
POINT_B = [-10.0, 10.0, 0.0, 80.0, 0.0, 80.0, 0.0]
MANUAL_MOVE = "P1 manual MoveJoint"


class InterlockTestCase(unittest.TestCase):
    app_class = HarnessApp

    def setUp(self):
        self.app = start_harness(self, self.app_class)
        self.app.feed_fresh_joints(HOME_JOINTS_DEG)
        self.pub = self.app.jog_publisher
        self.kord = self.app.fake_kord
        self.clock = self.app.clock
        self.move_joint = self.app.fake_motion.move_joint_client
        self.gripper = self.app.fake_gripper_client

    # -- operator / public requests ---------------------------------------
    def request_jog(self):
        """Press J1+: True iff the jog is live (keep-alive accepted and the
        next executor tick publishes a non-zero JogJoint)."""
        mark = self.pub.mark()
        live = press_jog(self.app)
        self.app.publish_jog()
        published = bool(nonzero(self.pub.messages(mark)))
        self.assertEqual(live, published, "harness: keep-alive and wire disagree")
        return published

    def release_jog(self):
        self.app.stop_jog()

    def start_phase1(self):
        return self.app.run_phase1_pick_place(**demo_task_kwargs())

    def start_run_ab(self):
        return self.app.run_ab(POINT_A, POINT_B, 10, 1, False)

    def manual_move(self):
        return self.app.move_point(POINT_A, 10, MANUAL_MOVE)

    # -- synchronisation helpers -------------------------------------------
    def script_rejected_movejoint(self):
        """A submitted MoveJoint is answered ``success=False`` at once, so the
        manual worker ends immediately (the submission is still recorded)."""
        self.move_joint.futures = [completed_future(success=False)]

    def join(self, prefix):
        alive = self.app.watcher.join(prefix)
        self.assertEqual(alive, [], f"workers did not finish: {alive}")

    def task_alive(self):
        return any(t.name.startswith("task-") and t.is_alive() for t in self.app.watcher.new_threads())

    def finish_task(self):
        """Abort the parked task; released KORD waits fail closed (no motion)."""
        self.app.request_abort()
        self.kord.is_live = False
        self.kord.release_all()
        self.join("task-")
        self.kord.is_live = True
        self.assertTrue(self.app.reset_task(), "harness: RESET after the task failed")

    def park_manual_move_in_motion(self):
        """Manual MoveJoint accepted and executing: motion_busy is True."""
        response = self.app.gated()
        self.move_joint.futures = [response]
        self.clock.park_next_sleep()
        self.assertTrue(self.manual_move())
        self.assertTrue(self.clock.parked.wait(HARNESS_TIMEOUT), "harness: motion loop not reached")
        self.assertTrue(self.app.motion_busy)
        return response

    def finish_manual_move(self, response):
        response.complete(success=False)
        self.clock.resume()
        self.join(MANUAL_MOVE)
        self.assertFalse(self.app.motion_busy)


class PositiveControls(InterlockTestCase):
    def test_control_idle_jog_is_accepted_and_released(self):
        self.assertTrue(self.request_jog())
        self.release_jog()
        self.assertFalse(self.app.jog_keepalive(0))

    def test_control_idle_phase1_start_is_accepted(self):
        self.assertTrue(self.start_phase1())
        self.join("task-")
        # Harness limitation (expected): no SystemState -> preflight stops it.
        self.assertEqual(self.app.process_state.snapshot()["process_step"], "PREFLIGHT_STATE")
        self.assertEqual(self.move_joint.count(), 0)

    def test_control_idle_task_reaches_preflight_kord_wait(self):
        self.app.feed_system_state(HOME_JOINTS_DEG)
        self.kord.hold = True
        self.assertTrue(self.start_phase1())
        self.assertTrue(self.kord.wait_until_parked(1))
        self.assertTrue(self.task_alive())
        self.assertFalse(self.app.motion_busy, "task_active must not imply motion_busy")
        self.finish_task()

    def test_control_idle_manual_movejoint_submits_request(self):
        self.script_rejected_movejoint()
        self.assertTrue(self.manual_move())
        self.join(MANUAL_MOVE)
        self.assertEqual(self.move_joint.count(), 1)

    def test_control_idle_manual_gripper_submits_do(self):
        self.assertTrue(self.app.gripper_close())
        self.join("gripper-")
        self.assertEqual(self.gripper.commands()[:1], [(GRIP_OUTPUT_INDEX, 1)])

    def test_control_existing_motion_busy_gate_rejects_jog(self):
        response = self.park_manual_move_in_motion()
        self.assertFalse(self.request_jog(), "existing motion_busy gate did not reject jog")
        self.finish_manual_move(response)
        self.assertTrue(self.request_jog(), "counterfactual: jog after the motion ended")


class A_JogWhileTaskActive(InterlockTestCase):
    def test_A1_jog_rejected_while_task_in_preflight_REPRODUCES_J3(self):
        self.app.feed_system_state(HOME_JOINTS_DEG)
        self.kord.hold = True
        self.assertTrue(self.start_phase1())
        self.assertTrue(self.kord.wait_until_parked(1))
        self.assertTrue(self.task_alive())
        self.assertFalse(self.app.motion_busy)
        self.assertFalse(self.request_jog(), "jog accepted while a task is active (preflight)")
        self.finish_task()
        self.assertTrue(self.request_jog(), "counterfactual: jog after the task ended")

    def test_A2_jog_rejected_in_gap_between_task_steps_REPRODUCES_J3(self):
        """run_ab: step 1 MoveJoint to A completes, step 2 waits: motion_busy is
        False while the task is still active."""
        self.kord.hold = True
        self.assertTrue(self.start_run_ab())
        self.assertTrue(self.kord.wait_until_parked(1))  # before step 1
        self.app.feed_fresh_joints(POINT_A)  # step 1 will see physical arrival at A
        self.kord.release_one()
        self.assertTrue(self.kord.wait_until_parked(2))  # step 2 waiting: the gap
        self.assertEqual(self.move_joint.count(), 1, "harness: step 1 did not run")
        self.assertTrue(self.task_alive())
        self.assertFalse(self.app.motion_busy)
        self.assertFalse(self.request_jog(), "jog accepted in the gap between task steps")
        self.finish_task()
        self.assertTrue(self.request_jog(), "counterfactual: jog after the task ended")


class B_RequestsWhileJogActive(InterlockTestCase):
    def test_B1_phase1_start_rejected_while_jog_active_REPRODUCES_J3(self):
        self.assertTrue(self.request_jog())
        started = self.start_phase1()
        self.join("task-")
        self.assertFalse(started, "Phase 1 task accepted while a jog is active")
        self.release_jog()
        self.assertTrue(self.start_phase1(), "counterfactual: start after jog release")

    def test_B2_manual_movejoint_rejected_while_jog_active_REPRODUCES_J3(self):
        self.script_rejected_movejoint()
        self.assertTrue(self.request_jog())
        started = self.manual_move()
        self.join(MANUAL_MOVE)
        self.assertEqual(self.move_joint.count(), 0, "MoveJoint submitted while a jog is active")
        self.assertFalse(started)
        self.release_jog()
        self.assertTrue(self.manual_move(), "counterfactual: MoveJoint after jog release")
        self.join(MANUAL_MOVE)
        self.assertEqual(self.move_joint.count(), 1)

    def test_B3_manual_gripper_rejected_while_jog_active_REPRODUCES_J3(self):
        self.assertTrue(self.request_jog())
        started = self.app.gripper_close()
        self.join("gripper-")
        self.assertEqual(self.gripper.commands(), [], "gripper DO submitted while a jog is active")
        self.assertFalse(started)
        self.release_jog()
        self.assertTrue(self.app.gripper_close(), "counterfactual: gripper after jog release")
        self.join("gripper-")
        self.assertEqual(self.gripper.commands()[:1], [(GRIP_OUTPUT_INDEX, 1)])


class C_JogWhileGripperBusy(InterlockTestCase):
    def test_C_jog_rejected_while_manual_gripper_busy_REPRODUCES_J3(self):
        response = self.app.gated()
        self.gripper.futures = [response]
        self.clock.park_next_sleep()  # parks inside the DO=1 response wait
        self.assertTrue(self.app.gripper_close())
        self.assertTrue(self.clock.parked.wait(HARNESS_TIMEOUT), "harness: DO wait not reached")
        self.assertTrue(self.app.gripper_busy)
        self.assertFalse(self.app.motion_busy)
        self.assertFalse(self.request_jog(), "jog accepted while the gripper is busy")
        response.complete()
        self.clock.resume()
        self.join("gripper-")
        self.assertFalse(self.app.gripper_busy)
        self.assertTrue(self.request_jog(), "counterfactual: jog after the gripper finished")


class D_TaskOrManualWhileAnotherOwner(InterlockTestCase):
    def test_D1_phase1_and_manual_rejected_while_another_task_active(self):
        self.kord.hold = True
        self.assertTrue(self.start_run_ab())
        self.assertTrue(self.kord.wait_until_parked(1))
        self.assertFalse(self.start_phase1())
        self.assertFalse(self.manual_move())
        self.assertEqual(self.move_joint.count(), 0)
        self.finish_task()
        self.assertTrue(self.start_phase1(), "counterfactual: start after the task ended")

    def test_D2_phase1_rejected_while_manual_motion_executing_REPRODUCES_J3(self):
        """Extension of J3 found in the P1 phase: manual ownership."""
        response = self.park_manual_move_in_motion()
        started = self.start_phase1()
        self.join("task-")
        self.assertFalse(started, "Phase 1 task accepted while a manual MoveJoint is executing")
        self.finish_manual_move(response)
        self.assertTrue(self.start_phase1(), "counterfactual: start after the manual motion")

    def test_D3_jog_rejected_while_manual_command_starts_REPRODUCES_J3(self):
        """Manual MoveJoint accepted, waiting for KORD before the motion lock:
        neither task_active nor motion_busy is set, yet the command is owned."""
        self.kord.hold = True
        self.assertTrue(self.manual_move())
        self.assertTrue(self.kord.wait_until_parked(1))
        self.assertFalse(self.app.motion_busy)
        self.assertFalse(self.request_jog(), "jog accepted while a manual MoveJoint is starting")
        self.kord.is_live = False  # the parked manual command fails closed
        self.kord.release_all()
        self.join(MANUAL_MOVE)
        self.assertEqual(self.move_joint.count(), 0)
        self.assertTrue(self.request_jog(), "counterfactual: jog after the manual command ended")

    def test_D4_phase1_rejected_while_manual_command_starts_REPRODUCES_J3(self):
        self.kord.hold = True
        self.assertTrue(self.manual_move())
        self.assertTrue(self.kord.wait_until_parked(1))
        started = self.start_phase1()
        self.assertFalse(started, "Phase 1 task accepted while a manual MoveJoint is starting")
        self.kord.is_live = False  # the parked manual command fails closed
        self.kord.release_all()
        self.join(MANUAL_MOVE)
        self.kord.is_live = True
        self.assertTrue(self.start_phase1(), "counterfactual: start after the manual command ended")


class ParkInTaskClaimApp(HarnessApp):
    """Parks one designated thread inside its "is a task running?" check.

    ``_task_thread_active`` is evaluated first (snapshot) and the thread parks
    before returning the value - exactly the check-then-start window. In an
    atomic implementation this check runs while ``_command_lock`` is held, so
    a concurrent start must wait; in a non-atomic one the concurrent start
    completes and the parked thread then acts on its stale answer. If the
    designated thread never calls ``_task_thread_active`` on its start path,
    the test reports that the hook point was not reached (fails loudly).
    """

    def __init__(self, **kwargs):
        self._park_thread = None
        self.gate_parked = threading.Event()
        self.gate_resume = threading.Event()
        super().__init__(**kwargs)
        self.release_hooks.append(self.gate_resume.set)

    def _task_thread_active(self):
        result = super()._task_thread_active()
        if self._park_thread is not None and threading.current_thread() is self._park_thread:
            self._park_thread = None
            self.gate_parked.set()
            if not self.gate_resume.wait(HARNESS_TIMEOUT):
                raise AssertionError("harness: parked task start was never resumed")
        return result


class E_ConcurrentTaskStart(InterlockTestCase):
    app_class = ParkInTaskClaimApp

    def test_E1_concurrent_task_starts_accept_exactly_one(self):
        """GUI start and MQTT-trigger start racing: exactly one task may start,
        and the check-then-claim is atomic (the second start waits)."""
        self.kord.hold = True  # any started task parks before its first motion
        results, errors = {}, []

        def start(key):
            results[key] = self.start_run_ab()

        first = threading.Thread(target=run_guarded(lambda: start("gui"), errors), name="p1-start-gui", daemon=True)
        self.app._park_thread = first
        first.start()
        if not self.app.gate_parked.wait(HARNESS_TIMEOUT):
            first.join(HARNESS_TIMEOUT)
            self.fail("hook point not reached: the task start path no longer calls _task_thread_active")
        second = threading.Thread(target=run_guarded(lambda: start("paho"), errors), name="p1-start-paho", daemon=True)
        second.start()
        second.join(SERIAL_GRACE_SEC)  # bound only: the outcome below does not depend on its length
        serialised = second.is_alive()
        self.app.gate_resume.set()
        first.join(HARNESS_TIMEOUT)
        second.join(HARNESS_TIMEOUT)
        self.assertFalse(first.is_alive() or second.is_alive(), "task starts did not finish")
        self.assertEqual(errors, [])
        tasks = [t for t in self.app.watcher.new_threads() if t.name.startswith("task-")]
        self.assertEqual(len(tasks), 1, f"{len(tasks)} task threads started concurrently")
        self.assertEqual(sorted(results.values()), [False, True])
        self.assertTrue(serialised, "the second start did not wait for the first claim: check-then-claim is not atomic")


class E_ArbitrationExtensions(InterlockTestCase):
    def connect_mqtt(self):
        self.app.fake_transport.callbacks["on_connect"](0)  # as the Paho thread would

    def arm_export(self):
        return self.app.start_mqtt_pick_place_process("export", **demo_task_kwargs())

    def test_E2_manual_rejected_while_aborted_manual_runs_and_abort_is_kept(self):
        response = self.park_manual_move_in_motion()
        self.app.request_abort()
        started = self.app.move_point(POINT_B, 10, "P1 second manual")
        self.assertFalse(started, "second manual command accepted while a manual command owns the robot")
        # No public observable: the abort flag is what the running worker polls.
        self.assertTrue(self.app._task_abort.is_set(), "the running manual command's ABORT was cleared")
        self.finish_manual_move(response)
        self.script_rejected_movejoint()
        self.assertTrue(self.manual_move(), "counterfactual: manual command after the first ended")
        self.join(MANUAL_MOVE)

    def test_E3_reset_rejected_while_manual_command_starts(self):
        self.kord.hold = True
        self.assertTrue(self.manual_move())
        self.assertTrue(self.kord.wait_until_parked(1))
        self.assertFalse(self.app.reset_task(), "RESET accepted while a manual command owns the robot")
        self.kord.is_live = False  # the parked manual command fails closed
        self.kord.release_all()
        self.join(MANUAL_MOVE)
        self.kord.is_live = True
        self.assertTrue(self.app.reset_task(), "counterfactual: RESET after the manual command ended")

    def test_E4_task_and_manual_rejected_while_jog_stop_pending(self):
        self.assertTrue(self.request_jog())
        self.pub.raise_error = True
        self.release_jog()  # the zero JogJoint fails -> J2 pending stop
        self.pub.raise_error = False
        self.assertFalse(self.start_phase1(), "task accepted while the jog stop was never published")
        self.script_rejected_movejoint()
        self.assertFalse(self.manual_move(), "manual command accepted while the jog stop was never published")
        self.join(MANUAL_MOVE)
        self.assertEqual(self.move_joint.count(), 0)
        self.release_jog()  # the zero is published -> latch cleared
        self.assertTrue(self.start_phase1(), "counterfactual: start after the zero was published")

    def test_E5_arming_rejected_while_jog_active(self):
        self.connect_mqtt()
        self.assertTrue(self.request_jog())
        self.assertFalse(self.arm_export(), "EXPORT armed while a jog is active")
        self.release_jog()
        self.assertTrue(self.arm_export(), "counterfactual: arming after jog release")

    def test_E6_jog_and_manual_rejected_while_export_armed(self):
        self.connect_mqtt()
        self.assertTrue(self.arm_export())
        self.assertFalse(self.request_jog(), "jog accepted while EXPORT is armed")
        self.script_rejected_movejoint()
        self.assertFalse(self.manual_move(), "manual MoveJoint accepted while EXPORT is armed")
        self.assertFalse(self.app.gripper_close(), "manual gripper accepted while EXPORT is armed")
        self.join(MANUAL_MOVE)
        self.join("gripper-")
        self.assertEqual(self.move_joint.count() + self.gripper.count(), 0)
        self.app.request_abort()  # cancels the armed job
        self.assertTrue(self.request_jog(), "counterfactual: jog after the armed job was cancelled")

    def test_E8_arming_rejected_while_manual_command_owns_robot(self):
        self.connect_mqtt()
        self.kord.hold = True
        self.assertTrue(self.manual_move())
        self.assertTrue(self.kord.wait_until_parked(1))
        self.assertFalse(self.arm_export(), "EXPORT armed while a manual command owns the robot")
        self.kord.is_live = False
        self.kord.release_all()
        self.join(MANUAL_MOVE)
        self.kord.is_live = True
        self.assertTrue(self.arm_export(), "counterfactual: arming after the manual command ended")

    def test_E9_arming_rejected_while_jog_stop_pending(self):
        self.connect_mqtt()
        self.assertTrue(self.request_jog())
        self.pub.raise_error = True
        self.release_jog()  # zero fails -> pending stop
        self.pub.raise_error = False
        self.assertFalse(self.arm_export(), "EXPORT armed while the jog stop was never published")
        self.release_jog()  # zero published -> latch cleared
        self.assertTrue(self.arm_export(), "counterfactual: arming after the zero was published")

    def test_E10_late_release_never_frees_a_newer_owner(self):
        # No public API hands out claim tokens; the claim helpers are the unit.
        stale, _ = self.app._try_acquire_command("manual", "first")
        self.app._release_command(stale)
        newer, _ = self.app._try_acquire_command("manual", "second")
        self.assertIsNotNone(newer)
        self.app._release_command(stale)  # late, duplicate release of the old claim
        self.assertFalse(self.request_jog(), "a stale release freed the newer owner")
        self.app._release_command(newer)
        self.assertTrue(self.request_jog(), "counterfactual: jog after the newer owner released")

    def test_E11a_manual_claim_released_when_worker_cannot_start(self):
        with mock.patch.object(core_module.threading, "Thread", FailingThread):
            with self.assertRaises(RuntimeError):
                self.manual_move()
        self.script_rejected_movejoint()
        self.assertTrue(self.manual_move(), "manual claim leaked after a failed worker start")
        self.join(MANUAL_MOVE)

    def test_E11c_manual_claim_released_when_begin_gate_raises(self):
        with mock.patch.object(self.app, "_begin_manual_command", side_effect=RuntimeError("fake gate failure")):
            with self.assertRaises(RuntimeError):
                self.manual_move()
        self.assertTrue(self.request_jog(), "manual claim leaked after _begin_manual_command raised")

    def test_E11b_task_claim_released_when_task_thread_cannot_be_created(self):
        with mock.patch.object(core_module.threading, "Thread", FailingThread):
            with self.assertRaises(RuntimeError):
                self.start_phase1()
        self.assertTrue(self.request_jog(), "task claim leaked after a failed task-thread creation")


class FailingThread:
    """Stands in for threading.Thread: construction fails (no thread is created)."""

    def __init__(self, *args, **kwargs):
        raise RuntimeError("fake: cannot create thread")


# ----------------------------------------------------------------------
# Static contracts: claim order and release point (C4, C8)
# ----------------------------------------------------------------------
MANUAL_ENTRY_POINTS = ("move_point", "cartesian_step", "move_linear_pose", "_start_gripper")
ROBOT_COMMAND_CALLS = {
    "_execute_move", "_execute_linear_delta", "_execute_linear_target", "gripper_pulse_blocking",
}
AFTER_RELEASE_ONLY = {"_gui_log", "_gui_completed", "_mqtt_publish"}


def _class_methods(source):
    tree = ast.parse(source)
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "RobotApplication")
    return {n.name: n for n in cls.body if isinstance(n, ast.FunctionDef)}


def _call_name(node):
    return node.func.attr if isinstance(node.func, ast.Attribute) else ast.unparse(node.func)


class E12_ClaimAndReleaseOrderContract(unittest.TestCase):
    def setUp(self):
        self.methods = _class_methods(CORE_PATH.read_text(encoding="utf-8"))

    def test_manual_entry_points_claim_before_begin_manual_command(self):
        for name in MANUAL_ENTRY_POINTS:
            with self.subTest(entry=name):
                calls = [n for n in ast.walk(self.methods[name]) if isinstance(n, ast.Call)]
                claim = [c.lineno for c in calls if _call_name(c) in ("_claim_command", "_try_acquire_command")]
                begin = [c.lineno for c in calls if _call_name(c) == "_begin_manual_command"]
                self.assertTrue(claim and begin, f"{name}: claim or _begin_manual_command missing")
                self.assertLess(min(claim), min(begin), f"{name}: claims after _begin_manual_command")

    def test_manual_workers_release_right_after_the_robot_command(self):
        for name in MANUAL_ENTRY_POINTS:
            with self.subTest(entry=name):
                worker = next(
                    n for n in ast.walk(self.methods[name]) if isinstance(n, ast.FunctionDef) and n.name == "worker"
                )
                guarded = [
                    t for t in ast.walk(worker)
                    if isinstance(t, ast.Try)
                    and any(isinstance(c, ast.Call) and _call_name(c) in ROBOT_COMMAND_CALLS
                            for s in t.body for c in ast.walk(s))
                    and any(isinstance(c, ast.Call) and _call_name(c) == "_release_command"
                            for s in t.finalbody for c in ast.walk(s))
                ]
                self.assertEqual(len(guarded), 1, f"{name}: robot command not wrapped by try/finally release")
                release_end = guarded[0].end_lineno
                late = [
                    c.lineno for c in ast.walk(worker)
                    if isinstance(c, ast.Call) and _call_name(c) in AFTER_RELEASE_ONLY and c.lineno < release_end
                ]
                self.assertEqual(late, [], f"{name}: logging/MQTT before the claim is released")


# ----------------------------------------------------------------------
# Static contract: _command_lock is a plain lock (only leaf locks nested)
# ----------------------------------------------------------------------
FORBIDDEN_UNDER_COMMAND_LOCK = {
    "_gui_log", "_log_warning", "_emit_status", "request_abort", "stop_jog", "set_app_enabled",
    "_set_process_state", "cancel_mqtt_process", "start", "Thread", "acquire", "jog_joint",
    "publish_jog", "_publish_jog_velocities", "_try_acquire_command", "_release_command",
}
ALLOWED_NESTED_UNDER_COMMAND_LOCK = {"self._jog_lock"}


def command_lock_report(source):
    """``(lock_ctor, {function: [calls/nested locks while _command_lock is held]})``,
    following calls into RobotApplication methods transitively."""
    tree = ast.parse(source)
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "RobotApplication")
    methods = {n.name: n for n in cls.body if isinstance(n, ast.FunctionDef)}

    def calls_under(root, skip=None):
        found = []
        for inner in ast.walk(root):
            if isinstance(inner, ast.With) and inner is not skip:
                found.append("with:" + ast.unparse(inner.items[0].context_expr))
            if isinstance(inner, ast.Call):
                f = inner.func
                found.append(f.attr if isinstance(f, ast.Attribute) else ast.unparse(f))
        return found

    lock_ctor, blocks = None, {}
    for func in methods.values():
        for node in ast.walk(func):
            if (
                isinstance(node, ast.Assign)
                and len(node.targets) == 1
                and ast.unparse(node.targets[0]) == "self._command_lock"
                and isinstance(node.value, ast.Call)
            ):
                lock_ctor = ast.unparse(node.value.func)
            if isinstance(node, ast.With) and any(
                ast.unparse(i.context_expr) == "self._command_lock" for i in node.items
            ):
                blocks.setdefault(func.name, []).extend(calls_under(node, skip=node))
    for calls in blocks.values():
        queue, seen = [c for c in calls if c in methods], set()
        while queue:
            name = queue.pop()
            if name in seen:
                continue
            seen.add(name)
            body = [c for stmt in methods[name].body for c in calls_under(stmt)]
            calls.extend(body)
            queue.extend(c for c in body if c in methods)
    return lock_ctor, blocks


def command_lock_violations(blocks):
    def bad(call):
        if call.startswith("with:"):
            return call[5:] not in ALLOWED_NESTED_UNDER_COMMAND_LOCK
        return call in FORBIDDEN_UNDER_COMMAND_LOCK or call.startswith("_mqtt")

    return {f: sorted({c for c in calls if bad(c)}) for f, calls in blocks.items() if any(bad(c) for c in calls)}


class E7_CommandLockLeafContract(unittest.TestCase):
    GOOD = (
        "class RobotApplication:\n"
        "    def _init_application(self):\n"
        "        self._command_lock = threading.Lock()\n"
        "    def _try_acquire_command(self, kind, name):\n"
        "        with self._command_lock:\n"
        "            with self._jog_lock:\n"
        "                active = self.jog_joint_id is not None\n"
        "            busy = self._task_thread_active()\n"
        "        self._gui_log('after release')\n"
        "    def _task_thread_active(self):\n"
        "        return self._task_thread.is_alive()\n"
    )

    def test_analyzer_positive_and_negative_controls(self):
        ctor, blocks = command_lock_report(self.GOOD)
        self.assertEqual(ctor, "threading.Lock")
        self.assertEqual(command_lock_violations(blocks), {})
        self.assertIn("is_alive", blocks["_try_acquire_command"])  # transitive scan works
        logged = self.GOOD.replace("busy = self._task_thread_active()", "self._gui_log('x')")
        self.assertEqual(command_lock_violations(command_lock_report(logged)[1]),
                         {"_try_acquire_command": ["_gui_log"]})
        other_lock = self.GOOD.replace("with self._jog_lock:", "with self._state_lock:")
        self.assertTrue(command_lock_violations(command_lock_report(other_lock)[1]))
        helper_logs = self.GOOD.replace("return self._task_thread.is_alive()", "self._emit_status()")
        self.assertTrue(command_lock_violations(command_lock_report(helper_logs)[1]))

    def test_core_command_lock_is_a_plain_leaf_lock(self):
        ctor, blocks = command_lock_report(CORE_PATH.read_text(encoding="utf-8"))
        self.assertEqual(ctor, "threading.Lock", "self._command_lock must be a plain threading.Lock")
        for name in ("_try_acquire_command", "_release_command", "jog_joint"):
            self.assertIn(name, blocks, f"{name} does not run under self._command_lock")
        self.assertEqual(command_lock_violations(blocks), {}, "forbidden work while holding _command_lock")

    def test_command_conflict_is_only_called_under_command_lock(self):
        tree = ast.parse(CORE_PATH.read_text(encoding="utf-8"))
        inside, everywhere = set(), []
        for node in ast.walk(tree):
            if isinstance(node, ast.With) and any(
                ast.unparse(i.context_expr) == "self._command_lock" for i in node.items
            ):
                inside.update(id(c) for c in ast.walk(node) if isinstance(c, ast.Call))
            if isinstance(node, ast.Call) and _call_name(node) == "_command_conflict":
                everywhere.append(node)
        self.assertTrue(everywhere, "no _command_conflict call found")
        outside = [c.lineno for c in everywhere if id(c) not in inside]
        self.assertEqual(outside, [], f"_command_conflict called without _command_lock at lines {outside}")


if __name__ == "__main__":
    unittest.main()
