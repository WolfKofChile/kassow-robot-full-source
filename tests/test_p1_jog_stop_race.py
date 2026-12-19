"""P1 regression tests: Jog Stop synchronisation (audit finding J2).

Production threading being modelled:

* ``RobotApplication.publish_jog`` runs every 10 ms on a ROS executor thread
  (``RosNode`` timer). It reads the jog state, builds ``jsvel`` and calls
  ``_publish_jog_velocities`` -> ``jog_pub.publish``.
* ``stop_jog`` runs on the Qt GUI thread (button release, APP disable), on
  the Paho thread (MQTT ``abort`` -> ``request_abort``) and on the executor
  thread (dead-man).

Contract (J2). A zero JogJoint on the wire is a command; it is not proof that
the robot stopped and it is not an emergency stop.

1. Once ``stop_jog`` has returned, no non-zero JogJoint is published until a
   new explicit ``jog_joint`` request. An in-flight non-zero publish may still
   reach the wire *before* Stop returns; that is allowed.
2. After Stop the last JogJoint on the wire is zero.
3. Repeated Stop calls are safe and keep the contract.
4. Two jog timer callbacks never overlap inside the publisher, and the
   ``RosNode`` jog timer is assigned to a dedicated
   ``MutuallyExclusiveCallbackGroup`` (static AST contract; no ROS node or
   DDS participant is created).
5. APP disable and MQTT abort cannot be undone by a jog request that was
   already in progress: a stale request must not revive the jog.
6. Fail closed. ``publish_jog`` never raises (an exception escaping a timer
   callback ends the rclpy executor's spin thread). A failed non-zero publish
   stops the jog. A failed zero publish latches a pending stop: new jog
   requests are rejected and the zero is retried on later ticks (at most
   JOG_ZERO_RETRY_TICKS times) until a zero is actually published or an
   explicit Stop publishes one. ``publish_jog`` never sends a non-zero
   JogJoint while APP is disabled.
7. ``_jog_lock`` is a plain leaf lock: nothing that logs, emits status, talks
   MQTT, aborts or takes another lock runs while it is held (static AST check).

Determinism: ``GatedJogPublisher`` holds the prepared non-zero message at the
preemption point until the test releases it. The only timed waits
(STOP_GRACE_SEC) are bounds that let a correctly serialised Stop wait behind
the in-flight publish. On the current (unserialised) code the awaited event
happens within microseconds; the bound only decides the result under a
scheduler stall longer than STOP_GRACE_SEC. Tests named ``..._REPRODUCES_J2``
are expected to fail until J2 is fixed.
"""

import ast
import threading
import unittest
from pathlib import Path
from unittest import mock

import kr810_gui.application.core as core_module
from kr810_gui.settings.motion import JOG_DEADMAN_SEC
from kr810_gui.settings.mqtt import MQTT_PREFIX
from tests.p1_fakes import (
    HARNESS_TIMEOUT,
    ZERO,
    HarnessApp,
    nonzero,
    press_jog,
    run_guarded,
    start_harness,
)

STOP_GRACE_SEC = 0.5
ROS_NODE_PATH = Path(__file__).resolve().parents[1] / "kr810_gui" / "ros_node.py"
CORE_PATH = Path(__file__).resolve().parents[1] / "kr810_gui" / "application" / "core.py"
# Contract 6: bounded zero retries after a failed zero publish (spec value).
JOG_ZERO_RETRY_TICKS = 50


def stale_nonzero_after(messages, stop_returned_at):
    """Contract 1 predicate: non-zero messages published after Stop returned."""
    return nonzero(messages[stop_returned_at:])


class JogStopTestCase(unittest.TestCase):
    app_class = HarnessApp

    def setUp(self):
        self.app = start_harness(self, self.app_class)
        self.pub = self.app.jog_publisher

    def press_jog(self):
        return press_jog(self.app)

    def tick(self, count=1):
        for _ in range(count):
            self.app.publish_jog()  # the 10 ms executor timer callback

    def thread(self, target, name, errors):
        thread = threading.Thread(target=run_guarded(target, errors), name=name, daemon=True)
        thread.start()
        return thread

    def stop_during_inflight_publish(self, stops=1):
        """An executor tick holds a prepared non-zero message; the GUI stops.

        Returns the wire index at the moment the last ``stop_jog`` returned.
        """
        self.assertTrue(self.press_jog(), "harness: jog not accepted while idle")
        self.pub.hold_next_nonzero = True
        errors = []
        tick = self.thread(self.app.publish_jog, "p1-executor-jog-tick", errors)
        self.assertTrue(self.pub.held.wait(HARNESS_TIMEOUT), "harness: no non-zero JogJoint prepared")

        returned = threading.Event()
        marks = []

        def gui_stop():
            for _ in range(stops):
                self.app.stop_jog()
            marks.append(self.pub.mark())  # the held publish is still held here
            returned.set()

        stopper = self.thread(gui_stop, "p1-gui-stop", errors)
        returned.wait(STOP_GRACE_SEC)  # bound only; see module docstring
        self.pub.release.set()
        tick.join(HARNESS_TIMEOUT)
        stopper.join(HARNESS_TIMEOUT)
        self.assertFalse(tick.is_alive(), "jog tick did not finish (deadlock?)")
        self.assertFalse(stopper.is_alive(), "Stop did not finish (deadlock?)")
        self.assertEqual(errors, [])
        return marks[0]


class ContractPredicateTests(unittest.TestCase):
    """Q3: the contract must accept a correct serialisation."""

    def test_inflight_publish_completing_before_the_final_zero_is_accepted(self):
        moving, stop_zero = [10.0] + [0.0] * 6, ZERO
        # Serialised Stop: in-flight non-zero, then Stop's zero, then Stop returns.
        self.assertEqual(stale_nonzero_after([moving, stop_zero], 2), [])
        # Unserialised Stop: zero, Stop returns, then the stale non-zero.
        self.assertEqual(stale_nonzero_after([stop_zero, moving], 1), [moving])


class ControlTests(JogStopTestCase):
    def test_control_sequential_stop_leaves_zero_last(self):
        self.assertTrue(self.press_jog())
        self.tick(2)
        self.app.stop_jog()
        stopped_at = self.pub.mark()
        self.tick(2)
        wire = self.pub.messages()
        self.assertEqual(len(nonzero(wire)), 2)
        self.assertEqual(stale_nonzero_after(wire, stopped_at), [])
        self.assertEqual(wire[-1], ZERO)


class InFlightStopTests(JogStopTestCase):
    def test_no_stale_nonzero_after_stop_returns_REPRODUCES_J2(self):
        stopped_at = self.stop_during_inflight_publish()
        self.tick(3)
        wire = self.pub.messages()
        self.assertEqual(stale_nonzero_after(wire, stopped_at), [], f"wire={wire}")

    def test_last_message_after_stop_is_zero_REPRODUCES_J2(self):
        self.stop_during_inflight_publish()
        self.tick(3)
        wire = self.pub.messages()
        self.assertEqual(wire[-1], ZERO, f"last JogJoint after Stop is non-zero; wire={wire}")

    def test_new_explicit_jog_is_required_after_inflight_stop(self):
        self.stop_during_inflight_publish()
        after_race = self.pub.mark()
        self.assertFalse(self.app.jog_keepalive(0), "keep-alive revived a stopped jog")
        self.tick(3)
        self.assertEqual(nonzero(self.pub.messages(after_race)), [])
        # Positive control: an explicit new request resumes publishing.
        self.assertTrue(self.press_jog())
        resumed_at = self.pub.mark()
        self.tick()
        self.assertTrue(nonzero(self.pub.messages(resumed_at)))


class RepeatedStopTests(JogStopTestCase):
    def test_repeated_stop_without_jog_publishes_zero_each_time(self):
        for _ in range(3):
            self.app.stop_jog()
        self.assertEqual(self.pub.messages(), [ZERO, ZERO, ZERO])
        self.assertFalse(self.app.jog_keepalive(0))

    def test_repeated_stop_during_inflight_publish_REPRODUCES_J2(self):
        stopped_at = self.stop_during_inflight_publish(stops=2)
        self.tick()
        wire = self.pub.messages()
        self.assertEqual(stale_nonzero_after(wire, stopped_at), [], f"wire={wire}")
        self.assertEqual(wire[-1], ZERO)

    def test_stop_survives_publisher_failure_and_requires_new_jog(self):
        self.assertTrue(self.press_jog())
        self.pub.raise_error = True
        self.app.stop_jog()  # must not raise
        self.app.stop_jog()
        self.pub.raise_error = False
        self.assertFalse(self.app.jog_keepalive(0))
        self.tick(2)
        self.assertEqual(nonzero(self.pub.messages()), [])


class TimerOverlapTests(JogStopTestCase):
    def test_two_jog_ticks_never_overlap_in_the_publisher_REPRODUCES_J2(self):
        self.assertTrue(self.press_jog())
        self.pub.hold_next_nonzero = True
        errors = []
        first = self.thread(self.app.publish_jog, "p1-jog-tick-1", errors)
        self.assertTrue(self.pub.held.wait(HARNESS_TIMEOUT))
        second = self.thread(self.app.publish_jog, "p1-jog-tick-2", errors)
        self.pub.overlap.wait(STOP_GRACE_SEC)  # bound only; serialised ticks never set it
        self.pub.release.set()
        first.join(HARNESS_TIMEOUT)
        second.join(HARNESS_TIMEOUT)
        self.assertFalse(first.is_alive() or second.is_alive(), "jog ticks did not finish")
        self.assertEqual(errors, [])
        self.assertEqual(self.pub.overlaps, 0, "two jog timer callbacks overlapped in the publisher")


# ----------------------------------------------------------------------
# Stale request revival (contract 5)
# ----------------------------------------------------------------------
class ParkAfterGateApp(HarnessApp):
    """Parks one designated thread when ``jog_joint`` reads ``_motion_busy``.

    In the current ``jog_joint`` that read happens after the APP-enabled check
    and before the jog state is written - the window in which a concurrent
    disable/abort can run. This hook is the one place where these tests rely
    on an implementation detail; if a future ``jog_joint`` no longer reads
    ``_motion_busy`` the test reports that the hook point was not reached
    (it fails loudly instead of passing).
    """

    def __init__(self, **kwargs):
        self._busy_value = False
        self._park_thread = None
        self.gate_parked = threading.Event()
        self.gate_resume = threading.Event()
        super().__init__(**kwargs)
        self.release_hooks.append(self.gate_resume.set)

    @property
    def _motion_busy(self):
        if self._park_thread is not None and threading.current_thread() is self._park_thread:
            self._park_thread = None
            self.gate_parked.set()
            if not self.gate_resume.wait(HARNESS_TIMEOUT):
                raise AssertionError("harness: parked jog request was never resumed")
        return self._busy_value

    @_motion_busy.setter
    def _motion_busy(self, value):
        self._busy_value = bool(value)


class StaleRequestRevivalTests(JogStopTestCase):
    app_class = ParkAfterGateApp

    def stale_request_across(self, interrupt):
        """Start a jog request, park it after its gate checks, run ``interrupt``
        on another thread, then let the stale request finish."""
        errors = []
        done = threading.Event()

        def request():
            self.app.jog_joint(0, 10.0)
            done.set()

        jog = threading.Thread(target=run_guarded(request, errors), name="p1-gui-jog-request", daemon=True)
        self.app._park_thread = jog
        jog.start()
        reached = self.app.gate_parked.wait(HARNESS_TIMEOUT)
        if not reached:
            jog.join(HARNESS_TIMEOUT)
            self.fail("hook point not reached: jog_joint no longer reads _motion_busy; update this test")
        interrupted = threading.Event()

        def run_interrupt():
            interrupt()
            interrupted.set()

        other = self.thread(run_interrupt, "p1-interrupt", errors)
        interrupted.wait(STOP_GRACE_SEC)  # bound only: a serialised gate may wait for the request
        self.app.gate_resume.set()
        jog.join(HARNESS_TIMEOUT)
        other.join(HARNESS_TIMEOUT)
        self.assertFalse(jog.is_alive() or other.is_alive(), "request/interrupt did not finish")
        self.assertEqual(errors, [])
        self.assertTrue(done.is_set())

    def assert_no_jog_published(self, context):
        self.app.jog_keepalive(0)  # a GUI keep-alive still arriving
        self.tick(2)
        self.assertEqual(nonzero(self.pub.messages()), [], f"stale jog request revived jog after {context}")

    def test_app_disable_is_not_undone_by_inflight_jog_request_REPRODUCES_J2(self):
        self.stale_request_across(lambda: self.app.set_app_enabled(False))
        self.assert_no_jog_published("APP disable")
        # Positive control: re-enable + new explicit request works.
        self.app.set_app_enabled(True)
        self.assertTrue(self.press_jog())
        self.tick()
        self.assertTrue(nonzero(self.pub.messages()))

    def test_mqtt_abort_is_not_undone_by_inflight_jog_request_REPRODUCES_J2(self):
        command = f"{MQTT_PREFIX}/command"
        self.stale_request_across(
            lambda: self.app.fake_transport.deliver(command, b'{"command": "abort"}')
        )
        self.assert_no_jog_published("MQTT abort")
        self.assertTrue(self.press_jog())
        self.tick()
        self.assertTrue(nonzero(self.pub.messages()))


# ----------------------------------------------------------------------
# Fail-closed publishing (contract 6)
# ----------------------------------------------------------------------
class FailClosedPublishTests(JogStopTestCase):
    def fail_publisher(self):
        """Swap in a publisher whose every call fails; returns the attempt log."""
        attempts = []
        original = self.app.jog_publisher

        def failing(jsvel):
            attempts.append([float(v) for v in jsvel])
            raise RuntimeError("fake jog publisher failure")

        self.app.jog_publisher = failing
        self.addCleanup(setattr, self.app, "jog_publisher", original)  # runs before harness cleanup
        return attempts, original

    def test_publish_jog_never_raises_when_nonzero_publish_fails(self):
        self.assertTrue(self.press_jog())
        self.pub.raise_error = True
        try:
            self.app.publish_jog()
        except Exception as exc:
            self.fail(f"publish_jog raised {type(exc).__name__}; it would end the executor spin thread")
        finally:
            self.pub.raise_error = False
        self.assertFalse(self.app.jog_keepalive(0), "jog still active after a failed non-zero publish")
        self.tick(2)
        self.assertEqual(nonzero(self.pub.messages()), [])

    def test_failed_zero_latches_pending_stop_and_rejects_new_jog(self):
        self.assertTrue(self.press_jog())
        self.pub.raise_error = True
        self.app.stop_jog()
        self.pub.raise_error = False  # healthy again, but no zero has been published yet
        self.assertFalse(self.press_jog(), "new jog accepted while the previous stop was never published")
        self.tick()
        self.assertEqual(nonzero(self.pub.messages()), [])

    def test_pending_stop_zero_is_retried_on_ticks_and_bounded(self):
        self.assertEqual(getattr(core_module, "_JOG_ZERO_RETRY_TICKS", None), JOG_ZERO_RETRY_TICKS)
        self.assertTrue(self.press_jog())
        attempts, _ = self.fail_publisher()
        self.app.stop_jog()
        self.tick(JOG_ZERO_RETRY_TICKS + 20)
        self.assertGreater(len(attempts), 1, "a failed zero was never retried")
        self.assertLessEqual(len(attempts), 1 + JOG_ZERO_RETRY_TICKS, "zero retries are not bounded")
        self.assertEqual(nonzero(attempts), [], "only zero may be retried")

    def test_retry_exhaustion_keeps_latch_until_an_explicit_stop_publishes_zero(self):
        """Exhausted retries must fail closed: jog stays blocked, reported once."""
        self.assertTrue(self.press_jog())
        _, original = self.fail_publisher()
        self.app.stop_jog()
        self.tick(JOG_ZERO_RETRY_TICKS + 20)
        self.app.jog_publisher = original  # healthy again; still no zero published
        self.assertFalse(self.press_jog(), "jog accepted after retries ran out without any zero")
        self.assertEqual(self.app.gui.text().count("retries exhausted"), 1)
        self.app.stop_jog()  # explicit Stop publishes the zero
        self.assertEqual(self.pub.messages()[-1:], [ZERO])
        self.assertTrue(self.press_jog(), "jog still blocked after an explicit Stop published a zero")

    def assert_latched_with_zero_only(self, attempts, expected_nonzero=0):
        self.assertEqual(len(nonzero(attempts)), expected_nonzero, f"attempts={attempts}")
        self.assertIn(ZERO, attempts, "no zero was attempted")
        self.app.jog_publisher = self.pub  # healthy again; no zero has been published yet
        self.assertFalse(self.press_jog(), "failed zero did not latch the pending stop")

    def test_deadman_with_failed_zero_latches_pending_stop(self):
        now = [1000.0]
        with mock.patch.object(core_module.time, "monotonic", side_effect=lambda: now[0]):
            self.assertTrue(self.press_jog())
            attempts, _ = self.fail_publisher()
            now[0] += JOG_DEADMAN_SEC + 0.01
            self.tick()
            self.assert_latched_with_zero_only(attempts)

    def test_app_guard_with_failed_zero_latches_pending_stop(self):
        self.assertTrue(self.press_jog())
        attempts, _ = self.fail_publisher()
        self.app.app_enabled = False
        self.tick()
        self.app.app_enabled = True
        self.assert_latched_with_zero_only(attempts)

    def test_failed_nonzero_then_failed_zero_latches_pending_stop(self):
        self.assertTrue(self.press_jog())
        attempts, _ = self.fail_publisher()
        self.tick()
        self.assertEqual(attempts[:1], [[10.0] + [0.0] * 6], "the non-zero publish was not attempted first")
        self.assert_latched_with_zero_only(attempts, expected_nonzero=1)

    def test_successful_zero_retry_clears_pending_stop_and_new_jog_is_accepted(self):
        self.assertTrue(self.press_jog())
        self.pub.raise_error = True
        self.app.stop_jog()
        self.pub.raise_error = False
        mark = self.pub.mark()
        self.tick()
        self.assertEqual(self.pub.messages(mark), [ZERO], "pending zero was not retried on the next tick")
        self.assertTrue(self.press_jog(), "jog still blocked after the zero was published")

    def test_explicit_stop_after_failed_zero_clears_pending_stop(self):
        """Characterisation: passes before J2 too (no latch existed); guards the
        clearing path of the new latch."""
        self.assertTrue(self.press_jog())
        self.pub.raise_error = True
        self.app.stop_jog()
        self.pub.raise_error = False
        self.app.stop_jog()  # publishes the zero
        self.assertEqual(self.pub.messages()[-1:], [ZERO])
        self.assertTrue(self.press_jog())

    def test_publish_jog_publishes_zero_not_nonzero_when_app_disabled(self):
        self.assertTrue(self.press_jog())
        self.app.app_enabled = False  # flag cleared without going through the stop path
        mark = self.pub.mark()
        self.tick()
        self.assertEqual(self.pub.messages(mark), [ZERO])
        self.assertFalse(self.app.jog_keepalive(0))


class DeadmanTests(JogStopTestCase):
    def test_deadman_expiry_uses_stop_path_and_requires_new_press(self):
        """Characterisation: the dead-man already stopped the jog before J2;
        this pins it while the stop path is refactored."""
        now = [1000.0]
        with mock.patch.object(core_module.time, "monotonic", side_effect=lambda: now[0]):
            self.assertTrue(self.press_jog())
            self.tick()
            self.assertEqual(len(nonzero(self.pub.messages())), 1)
            now[0] += JOG_DEADMAN_SEC + 0.01
            mark = self.pub.mark()
            self.tick()
            self.assertEqual(self.pub.messages(mark), [ZERO])
            self.assertFalse(self.app.jog_keepalive(0), "keep-alive revived a dead-man-stopped jog")
            self.tick(2)
            self.assertEqual(nonzero(self.pub.messages(mark)), [])
            self.assertTrue(self.press_jog())
            resumed = self.pub.mark()
            self.tick()
            self.assertTrue(nonzero(self.pub.messages(resumed)))


# ----------------------------------------------------------------------
# Static contract: _jog_lock is a plain leaf lock (contract 7)
# ----------------------------------------------------------------------
FORBIDDEN_UNDER_JOG_LOCK = {
    "_gui_log", "_log_warning", "_emit_status", "request_abort", "set_app_enabled",
    "stop_jog", "_set_process_state", "acquire", "cancel_mqtt_process",
}


def _calls_under(root, skip=None):
    """Call names (and nested ``with`` targets) anywhere under ``root``."""
    calls = []
    for inner in ast.walk(root):
        if isinstance(inner, ast.With) and inner is not skip:
            calls.append("nested-with:" + ast.unparse(inner.items[0].context_expr))
        if isinstance(inner, ast.Call):
            func_expr = inner.func
            calls.append(func_expr.attr if isinstance(func_expr, ast.Attribute) else ast.unparse(func_expr))
    return calls


def jog_lock_report(source):
    """Return ``(lock_ctor, {function: [calls made while _jog_lock is held]})``.

    Transitive within RobotApplication: a lock block's calls to methods of the
    class, and every ``*_locked`` helper, are scanned as running under the lock.
    """
    tree = ast.parse(source)
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "RobotApplication")
    methods = {n.name: n for n in cls.body if isinstance(n, ast.FunctionDef)}
    lock_ctor, blocks = None, {}
    for func in methods.values():
        for node in ast.walk(func):
            if (
                isinstance(node, ast.Assign)
                and len(node.targets) == 1
                and ast.unparse(node.targets[0]) == "self._jog_lock"
                and isinstance(node.value, ast.Call)
            ):
                lock_ctor = ast.unparse(node.value.func)
            if isinstance(node, ast.With) and any(
                ast.unparse(item.context_expr) == "self._jog_lock" for item in node.items
            ):
                blocks.setdefault(func.name, []).extend(_calls_under(node, skip=node))
    helpers = [name for name in methods if name.endswith("_locked")]
    for calls in blocks.values():
        queue, seen = [c for c in calls if c in methods] + helpers, set()
        while queue:
            name = queue.pop()
            if name in seen:
                continue
            seen.add(name)
            body_calls = [c for stmt in methods[name].body for c in _calls_under(stmt)]
            calls.extend(body_calls)
            queue.extend(c for c in body_calls if c in methods)
    return lock_ctor, blocks


def forbidden_calls(blocks):
    return {
        func: sorted({c for c in calls if c in FORBIDDEN_UNDER_JOG_LOCK or c.startswith(("_mqtt", "nested-with:"))})
        for func, calls in blocks.items()
        if any(c in FORBIDDEN_UNDER_JOG_LOCK or c.startswith(("_mqtt", "nested-with:")) for c in calls)
    }


class JogLockLeafContractTests(unittest.TestCase):
    GOOD = (
        "class RobotApplication:\n"
        "    def _init_application(self):\n"
        "        self._jog_lock = threading.Lock()\n"
        "    def stop_jog(self):\n"
        "        with self._jog_lock:\n"
        "            error = self._stop_jog_locked()\n"
        "        if error:\n"
        "            self._log_warning('x')\n"
    )

    def test_analyzer_positive_and_negative_controls(self):
        ctor, blocks = jog_lock_report(self.GOOD)
        self.assertEqual(ctor, "threading.Lock")
        self.assertEqual(blocks, {"stop_jog": ["_stop_jog_locked"]})
        self.assertEqual(forbidden_calls(blocks), {})
        bad = self.GOOD.replace("error = self._stop_jog_locked()", "self._gui_log('x')")
        self.assertEqual(forbidden_calls(jog_lock_report(bad)[1]), {"stop_jog": ["_gui_log"]})
        nested = self.GOOD.replace(
            "error = self._stop_jog_locked()", "with self._state_lock:\n                pass"
        )
        self.assertTrue(forbidden_calls(jog_lock_report(nested)[1]))
        self.assertEqual(jog_lock_report(self.GOOD.replace("threading.Lock", "threading.RLock"))[0],
                         "threading.RLock")
        # Transitive: a forbidden call inside a *_locked helper is detected.
        helper = self.GOOD + "    def _stop_jog_locked(self):\n        self._gui_log('x')\n"
        self.assertEqual(forbidden_calls(jog_lock_report(helper)[1]), {"stop_jog": ["_gui_log"]})
        clean = self.GOOD + "    def _stop_jog_locked(self):\n        self._publish_jog_velocities([0.0])\n"
        self.assertEqual(forbidden_calls(jog_lock_report(clean)[1]), {})

    def test_core_jog_lock_is_a_plain_leaf_lock(self):
        ctor, blocks = jog_lock_report(CORE_PATH.read_text(encoding="utf-8"))
        self.assertEqual(ctor, "threading.Lock", "self._jog_lock must be a plain threading.Lock")
        for name in ("publish_jog", "jog_joint", "jog_keepalive", "stop_jog"):
            self.assertIn(name, blocks, f"{name} does not run under self._jog_lock")
        self.assertEqual(forbidden_calls(blocks), {}, "forbidden calls while holding _jog_lock")


# ----------------------------------------------------------------------
# Static contract: jog timer callback group (contract 4)
# ----------------------------------------------------------------------
def jog_timer_group_contract(source):
    """Return ``(timer_found, group_ctor, dedicated)`` for ``RosNode.__init__``."""
    tree = ast.parse(source)
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "RosNode")
    init = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "__init__")
    constructors, uses, timer_group = {}, {}, None
    timer_found = False
    for node in ast.walk(init):
        if (
            isinstance(node, ast.Assign)
            and len(node.targets) == 1
            and isinstance(node.targets[0], ast.Attribute)
            and ast.unparse(node.targets[0].value) == "self"
            and isinstance(node.value, ast.Call)
        ):
            constructors[node.targets[0].attr] = ast.unparse(node.value.func)
        if isinstance(node, ast.Call):
            for keyword in node.keywords:
                if keyword.arg == "callback_group" and isinstance(keyword.value, ast.Attribute):
                    uses[keyword.value.attr] = uses.get(keyword.value.attr, 0) + 1
            if (
                ast.unparse(node.func) == "self.create_timer"
                and len(node.args) >= 2
                and ast.unparse(node.args[1]) == "self.publish_jog"
            ):
                timer_found = True
                group = {k.arg: k.value for k in node.keywords}.get("callback_group")
                if isinstance(group, ast.Attribute):
                    timer_group = group.attr
    if timer_group is None:
        return timer_found, None, False
    return timer_found, constructors.get(timer_group), uses.get(timer_group, 0) == 1


class JogTimerCallbackGroupContractTests(unittest.TestCase):
    GOOD = (
        "class RosNode:\n"
        "    def __init__(self):\n"
        "        self._jog_group = MutuallyExclusiveCallbackGroup()\n"
        "        self._state_group = ReentrantCallbackGroup()\n"
        "        self.create_timer(0.01, self.publish_jog, callback_group=self._jog_group)\n"
        "        self.create_timer(1.0, self.other, callback_group=self._state_group)\n"
    )

    def test_analyzer_positive_and_negative_controls(self):
        self.assertEqual(jog_timer_group_contract(self.GOOD), (True, "MutuallyExclusiveCallbackGroup", True))
        reentrant = self.GOOD.replace(
            "self._jog_group = MutuallyExclusiveCallbackGroup()", "self._jog_group = ReentrantCallbackGroup()"
        )
        self.assertEqual(jog_timer_group_contract(reentrant)[1], "ReentrantCallbackGroup")
        shared = self.GOOD.replace("self.other, callback_group=self._state_group", "self.other, callback_group=self._jog_group")
        self.assertFalse(jog_timer_group_contract(shared)[2])
        missing = self.GOOD.replace(", callback_group=self._jog_group)", ")", 1)
        self.assertEqual(jog_timer_group_contract(missing)[:2], (True, None))

    def test_ros_node_jog_timer_uses_dedicated_mutually_exclusive_group_REPRODUCES_J2(self):
        found, ctor, dedicated = jog_timer_group_contract(ROS_NODE_PATH.read_text(encoding="utf-8"))
        self.assertTrue(found, "jog timer (create_timer(..., self.publish_jog, ...)) not found in RosNode")
        self.assertIsNotNone(ctor, "jog timer has no callback_group")
        self.assertTrue(
            ctor.endswith("MutuallyExclusiveCallbackGroup"),
            f"jog timer callback group is {ctor}, not a MutuallyExclusiveCallbackGroup",
        )
        self.assertTrue(dedicated, "jog timer callback group is shared with other entities")


if __name__ == "__main__":
    unittest.main()
