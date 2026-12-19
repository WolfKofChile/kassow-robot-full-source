"""Shared fakes for the P1 regression tests (audit findings J1-J3).

``HarnessApp`` binds the production ``RobotApplication`` to in-memory fakes,
the same way the offline backend binds it to the simulated cell, so no
second command path exists. It uses no rclpy, kr_msgs, KORD helper, socket,
MQTT broker, Qt or hardware, and no real runtime file (telemetry is a
``NullRecorder``; the MQTT route file is in a temporary directory). This is
verified by tests/test_p1_harness_isolation.py.

Each fake documents its own determinism mechanism; ``start_harness``
documents cleanup. The contracts under test are documented in the test
modules, not here.

This module is a helper, not a test module, so unittest does not collect it.
"""

import tempfile
import threading
import time
from pathlib import Path
from types import SimpleNamespace

from kr810_gui.application.core import RobotApplication
from kr810_gui.ros.services import build_move_joint_request, build_move_linear_request
from kr810_gui.runtime.mqtt_flow_config import MqttFlowConfigRepository
from kr810_gui.settings.motion import HOME_JOINTS_DEG
from kr810_gui.telemetry import NullRecorder

# Upper bound for any harness wait. Reaching it means the harness is broken or
# the code under test deadlocked; it is reported as an error, never a pass.
HARNESS_TIMEOUT = 5.0
ZERO = [0.0] * 7


# ----------------------------------------------------------------------
# Service fakes
# ----------------------------------------------------------------------
class SimpleRequest:
    """Plain request object (stands in for kr_msgs request types)."""


class FakeResult:
    def __init__(self, success=True):
        self.success = bool(success)


class GatedFuture:
    """rclpy-Future-like service response, completed only by the test.

    ``success=True`` models the controller's acknowledgement only. A future
    that never completes models a lost or late response; the request may
    still have been applied by the controller.
    """

    def __init__(self, success=True):
        self._done = threading.Event()
        self._success = bool(success)
        self._exception = None

    def done(self):
        return self._done.is_set()

    def result(self):
        if self._exception is not None:
            raise self._exception
        return FakeResult(self._success)

    def complete(self, success=None):
        if success is not None:
            self._success = bool(success)
        self._done.set()

    def fail(self, exception):
        self._exception = exception
        self._done.set()


def completed_future(success=True):
    future = GatedFuture(success)
    future.complete()
    return future


def failed_future(exception=None):
    future = GatedFuture()
    future.fail(exception or RuntimeError("fake service error"))
    return future


def never_completing_future():
    return GatedFuture()


class RecordingClient:
    """Service-client fake recording every submitted request.

    * ``futures`` are handed out in call order; afterwards an immediately
      successful future is returned.
    * ``availability``: ``True``/``False`` for every ``wait_for_service``
      check, or a list consumed per check (the last value repeats).
    * ``remove_pending_request`` is recorded only. Removing a pending future
      on the client side never retracts a request already submitted.
    * ``max_calls`` is a runaway guard: beyond it ``limit_exceeded`` is set
      and the call raises, so an unbounded retry loop cannot hang a test.
    """

    def __init__(self, futures=None, *, availability=True, clock=None, on_call=None, max_calls=50):
        self.futures = list(futures or [])
        self.availability = availability
        self.clock = clock
        self.on_call = on_call
        self.max_calls = int(max_calls)
        self.requests = []
        self.call_times = []
        self.removed = []
        self.service_checks = 0
        self.limit_exceeded = False
        self.called = threading.Event()
        self._lock = threading.Lock()

    def wait_for_service(self, timeout_sec=None):
        with self._lock:
            index = self.service_checks
            self.service_checks += 1
        if isinstance(self.availability, (list, tuple)):
            if not self.availability:
                return True
            return bool(self.availability[min(index, len(self.availability) - 1)])
        return bool(self.availability)

    def call_async(self, request):
        with self._lock:
            self.requests.append(request)
            self.call_times.append(self.clock.monotonic() if self.clock is not None else None)
            count = len(self.requests)
            future = self.futures.pop(0) if self.futures else completed_future()
        if callable(self.on_call):
            self.on_call(request)
        self.called.set()
        if count > self.max_calls:
            self.limit_exceeded = True
            raise AssertionError(f"runaway guard: more than {self.max_calls} service calls")
        return future

    def remove_pending_request(self, future):
        with self._lock:
            self.removed.append(future)

    def commands(self):
        """Submitted ``(index, value)`` pairs, for digital-output requests."""
        with self._lock:
            return [(int(r.index), int(r.value)) for r in self.requests]

    def count(self):
        with self._lock:
            return len(self.requests)


# ----------------------------------------------------------------------
# Time and feedback fakes
# ----------------------------------------------------------------------
class ControlledClock:
    """Monotonic clock driven by ``sleep``; nothing really waits.

    ``park_next_sleep()`` makes the next ``sleep`` call block the calling
    worker - at a known point of the production loop - until ``resume()``;
    ``parked`` is set when that point is reached. ``limit_sec`` is a runaway
    guard on simulated time.
    """

    def __init__(self, start=100.0, limit_sec=7200.0):
        self._lock = threading.Lock()
        self.start = float(start)
        self.now = float(start)
        self.limit = float(start) + float(limit_sec)
        self.limit_exceeded = False
        self.sleeps = []
        self._park_armed = False
        self.parked = threading.Event()
        self._resume = threading.Event()

    def monotonic(self):
        with self._lock:
            return self.now

    def sleep(self, seconds):
        with self._lock:
            self.sleeps.append(float(seconds))
            park = self._park_armed
            self._park_armed = False
        if park:
            self.parked.set()
            if not self._resume.wait(HARNESS_TIMEOUT):
                raise AssertionError("harness: parked worker was never resumed")
        with self._lock:
            self.now += max(float(seconds), 0.001)
            exceeded = self.now > self.limit
            if exceeded:
                self.limit_exceeded = True
        if exceeded:
            raise AssertionError("runaway guard: simulated time limit exceeded")

    def park_next_sleep(self):
        self.parked.clear()
        self._resume.clear()
        with self._lock:
            self._park_armed = True

    def resume(self):
        self._resume.set()

    def elapsed(self):
        with self._lock:
            return self.now - self.start


class FakeKord:
    """Direct-KORD adapter fake (no helper process, no UDP).

    With ``hold = True`` every ``wait_for_feedback`` caller is parked until
    ``release_one`` / ``release_all``; ``wait_until_parked(n)`` waits for the
    n-th parked call. This gives deterministic windows such as "task thread
    alive, no motion command in flight yet".
    """

    last_error = ""

    def __init__(self, live=True):
        self.is_live = bool(live)
        self.hold = False
        self.waits = 0
        self.released = 0
        self._cond = threading.Condition()

    def ensure_started(self, force=False):
        pass

    def live(self, max_age_sec=0.75):
        return self.is_live

    def wait_for_feedback(self, timeout_sec=5.0):
        with self._cond:
            if self.hold:
                self.waits += 1
                ticket = self.waits
                self._cond.notify_all()
                released = self._cond.wait_for(
                    lambda: self.released >= ticket or not self.hold, HARNESS_TIMEOUT
                )
                if not released:
                    raise AssertionError("harness: KORD wait was never released")
        return self.is_live

    def wait_until_parked(self, count, timeout=HARNESS_TIMEOUT):
        with self._cond:
            return self._cond.wait_for(lambda: self.waits >= count, timeout)

    def release_one(self):
        with self._cond:
            self.released += 1
            self._cond.notify_all()

    def release_all(self):
        with self._cond:
            self.hold = False
            self._cond.notify_all()

    def stop(self):
        pass


class FakeMotionAdapter:
    """``RosMotionServiceAdapter`` stand-in using the production request builders."""

    def __init__(self, move_joint_futures=None, move_linear_futures=None, on_move_joint=None):
        self.move_joint_client = RecordingClient(move_joint_futures, on_call=on_move_joint)
        self.move_linear_client = RecordingClient(move_linear_futures)

    def move_joint_request(self, target_joints_deg, speed_deg_s):
        return build_move_joint_request(SimpleRequest, target_joints_deg, speed_deg_s)

    def move_linear_request(self, position_mm, orientation_deg, speed_mm_s):
        return build_move_linear_request(SimpleRequest, position_mm, orientation_deg, speed_mm_s)


class NoClientTransport:
    """MQTT transport without a client: the core's publish path returns early.

    ``deliver`` invokes the registered ``on_message`` callback exactly as the
    Paho network thread would, without any broker.
    """

    client = None
    host = "p1-harness-no-broker"
    port = 0
    last_error = ""

    def __init__(self):
        self.callbacks = {}

    def set_subscriptions(self, subscriptions):
        return True

    def set_callbacks(self, **callbacks):
        self.callbacks = dict(callbacks)

    def start(self):
        return True

    def stop(self):
        pass

    def deliver(self, topic, payload, retained=False):
        self.callbacks["on_message"](topic, payload, retained)

    def publish(self, *args, **kwargs):  # pragma: no cover - must never run
        raise AssertionError("P1 harness must never publish MQTT")


# ----------------------------------------------------------------------
# Jog publisher fake
# ----------------------------------------------------------------------
def nonzero(messages):
    return [m for m in messages if any(m)]


class GatedJogPublisher:
    """Stands in for ``RosNode._publish_jog_velocities`` -> ``jog_pub.publish``.

    ``wire`` is the order in which JogJoint messages would reach the
    middleware. ``hold_next_nonzero`` blocks the next non-zero message after it has been
    prepared and before it reaches the wire - the point where the executor
    thread can be preempted - until ``release`` is set. Concurrent entries
    are counted in ``overlaps`` (``overlap`` is set on the first one).
    """

    def __init__(self):
        self._lock = threading.Lock()
        self.wire = []
        self.hold_next_nonzero = False
        self.held = threading.Event()
        self.release = threading.Event()
        self.raise_error = False
        self.overlaps = 0
        self.overlap = threading.Event()
        self._in_progress = 0

    def __call__(self, jsvel):
        values = [float(value) for value in jsvel]
        if self.raise_error:
            raise RuntimeError("fake jog publisher failure")
        with self._lock:
            self._in_progress += 1
            if self._in_progress > 1:
                self.overlaps += 1
                self.overlap.set()
            hold = any(values) and self.hold_next_nonzero
            if hold:
                self.hold_next_nonzero = False
        try:
            if hold:
                self.held.set()
                if not self.release.wait(HARNESS_TIMEOUT):
                    raise AssertionError("harness: held JogJoint publish was never released")
            with self._lock:
                self.wire.append(values)
        finally:
            with self._lock:
                self._in_progress -= 1

    def mark(self):
        with self._lock:
            return len(self.wire)

    def messages(self, since=0):
        with self._lock:
            return [list(message) for message in self.wire[since:]]


# ----------------------------------------------------------------------
# Application harness
# ----------------------------------------------------------------------
class FakeGui:
    """Collects log lines; no Qt."""

    class _Signal:
        def __init__(self, sink=None):
            self.sink = sink

        def emit(self, value):
            if self.sink is not None:
                self.sink(value)

    def __init__(self):
        self._lock = threading.Lock()
        self.logs = []
        self.log_signal = self._Signal(self._log)
        self.status_signal = self._Signal()
        self.completed_signal = self._Signal()
        self.joint_update_signal = self._Signal()
        self.remote_command_signal = self._Signal()

    def _log(self, text):
        with self._lock:
            self.logs.append(str(text))

    def get_speed(self):
        return 10.0

    def text(self):
        with self._lock:
            return "\n".join(self.logs)


class HarnessApp(RobotApplication):
    """The production application core bound to the fakes above."""

    backend_name = "P1 TEST HARNESS"

    def __init__(self, *, tmpdir, gripper_futures=None, move_joint_futures=None, on_move_joint=None):
        self.clock = ControlledClock()
        self.fake_kord = FakeKord(live=True)
        self.jog_publisher = GatedJogPublisher()
        self.fake_motion = FakeMotionAdapter(move_joint_futures, on_move_joint=on_move_joint)
        self.fake_gripper_client = RecordingClient(gripper_futures, clock=self.clock)
        self.fake_transport = NoClientTransport()
        self.tracked_futures = []
        self.release_hooks = []
        self._init_application(
            kord=self.fake_kord,
            ros_motion=self.fake_motion,
            gripper_client=self.fake_gripper_client,
            gripper_request_factory=SimpleRequest,
            mqtt_transport=self.fake_transport,
            mqtt_flow_repository=MqttFlowConfigRepository(Path(tmpdir) / "mqtt_flow.json"),
            telemetry=NullRecorder(),
            process_dir=Path(tmpdir) / "process",
        )
        self.gui = FakeGui()  # set directly: set_gui would also start KORD
        # Controllers run on the ControlledClock (this instance only).
        for controller in (self.motion_controller, self.gripper_controller):
            controller.monotonic = self.clock.monotonic
            controller.sleep = self.clock.sleep

    def _publish_jog_velocities(self, jsvel):
        self.jog_publisher(jsvel)

    def gated(self, success=True):
        """A response future the cleanup will complete if the test does not."""
        future = GatedFuture(success)
        self.tracked_futures.append(future)
        return future

    def feed_fresh_joints(self, joints=None):
        """One fresh direct-KORD sample (default: exactly at HOME)."""
        values = [float(v) for v in (joints if joints is not None else HOME_JOINTS_DEG)]
        self._on_kord_sample(values, None, time.monotonic())

    def feed_system_state(self, joints=None):
        """One Kassow SystemState message through the public ROS callback."""
        values = [float(v) for v in (joints if joints is not None else HOME_JOINTS_DEG)]
        self.state_callback(
            SimpleNamespace(
                sensed_pos=values,
                pos=[500.0, 0.0, 300.0],
                rot=[180.0, 0.0, 0.0],
                robot_state=SimpleNamespace(str="STANDBY"),
                robot_mode=SimpleNamespace(str="AUTONOMOUS"),
            )
        )


class ThreadWatcher:
    """Joins every thread started after construction."""

    def __init__(self):
        self._before = set(threading.enumerate())

    def new_threads(self):
        current = threading.current_thread()
        return [t for t in threading.enumerate() if t not in self._before and t is not current]

    def join(self, prefix="", timeout=HARNESS_TIMEOUT):
        deadline = time.monotonic() + timeout
        for thread in self.new_threads():
            if thread.name.startswith(prefix):
                thread.join(max(0.0, deadline - time.monotonic()))
        return [t.name for t in self.new_threads() if t.name.startswith(prefix) and t.is_alive()]

    def assert_all_finished(self):
        alive = self.join()
        if alive:
            raise AssertionError(f"threads still alive after cleanup: {alive}")


def release_everything(app):
    """Free every gate so that no worker can stay parked (cleanup).

    Every step runs even if an earlier one raises; errors are re-raised
    together at the end so a cleanup problem is never silent.
    """

    def complete_tracked():
        for future in app.tracked_futures:
            if not future.done():
                future.complete(success=False)

    def kord_fail_closed():
        app.fake_kord.is_live = False  # released KORD waits fail: no motion follows
        app.fake_kord.release_all()

    steps = [app.jog_publisher.release.set, *app.release_hooks, app.request_abort,
             kord_fail_closed, complete_tracked, app.clock.resume]
    errors = []
    for step in steps:
        try:
            step()
        except Exception as exc:  # pragma: no cover - reported below
            errors.append(f"{getattr(step, '__name__', step)}: {type(exc).__name__}: {exc}")
    if errors:
        raise AssertionError(f"harness cleanup errors: {errors}")


def press_jog(app, joint=0, velocity=10.0):
    """Operator press on a jog button; True iff the jog is active (public keep-alive)."""
    app.jog_joint(joint, velocity)
    return app.jog_keepalive(joint)


def start_harness(testcase, app_class=HarnessApp, *, enable=True, **kwargs):
    """Create a harness app whose cleanup always runs (also after a failed
    assertion), in this order: release all gates -> join every thread the
    test started (alive threads are reported) -> app.shutdown -> temp dir."""
    tmp = tempfile.TemporaryDirectory()
    testcase.addCleanup(tmp.cleanup)
    watcher = ThreadWatcher()
    app = app_class(tmpdir=tmp.name, **kwargs)
    testcase.addCleanup(app.shutdown)
    testcase.addCleanup(watcher.assert_all_finished)
    testcase.addCleanup(release_everything, app)
    app.watcher = watcher
    if enable:
        app.set_app_enabled(True)  # fake harness instance only
    return app


def run_guarded(target, errors):
    """Run ``target`` and collect any exception into ``errors`` (thread helper)."""

    def runner():
        try:
            target()
        except BaseException as exc:  # pragma: no cover - reported by the test
            errors.append(exc)

    return runner
