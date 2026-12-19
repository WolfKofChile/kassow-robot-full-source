"""In-process simulation of the KR810 cell for offline development.

Nothing in this module opens a network socket, starts ROS, talks to KORD or
moves hardware. It provides drop-in fakes for the objects the application
core expects (see ``application/core.py``):

* :class:`SimulatedRobot`        - joint/TCP state with constant-velocity MoveJoint,
  MoveLinear and jog, plus simple fault injection
* :class:`SimulatedKord`         - direct-feedback adapter (``live``, ``wait_for_feedback`` ...)
* :class:`SimulatedMotionAdapter` / :class:`SimulatedGripperClient` - service clients
* :class:`LoopbackBroker`        - in-memory MQTT broker with retained messages
* :class:`SimulatedCell`         - ESP32 sensor + conveyor following the lab
  MASTER flow: trigger (``CONVOFF``) when an EXPORT/IMPORT is armed, conveyor
  resumes on the completion (``CONVON``)

Kinematics are intentionally simple: there is no inverse kinematics. A
MoveLinear target that matches a registered taught pose also moves the joints
to that pose (so the 3D model follows the A'<->A approach); any other
MoveLinear moves the TCP only.
"""

import json
import math
import queue
import random
import threading
import time
from types import SimpleNamespace

import numpy as np

from ..kinematics import load_kr810_chain, solve_ik
from ..ros.services import build_move_joint_request, build_move_linear_request
from ..ros.state import NormalizedSystemState


def _wrap_deg(value):
    return (float(value) + 180.0) % 360.0 - 180.0


class _Motion:
    def __init__(self, kind, joints_target, tcp_target, duration, future):
        self.kind = kind
        self.joints_target = joints_target
        self.tcp_target = tcp_target
        self.duration = max(1e-3, float(duration))
        self.future = future
        self.started = None
        self.joints_start = None
        self.tcp_start = None


class SimFuture:
    """Minimal rclpy-like future."""

    def __init__(self):
        self._event = threading.Event()
        self._result = None
        self._exception = None

    def done(self):
        return self._event.is_set()

    def result(self):
        if self._exception is not None:
            raise self._exception
        return self._result

    def set_result(self, success=True):
        self._result = SimpleNamespace(success=bool(success))
        self._event.set()

    def set_exception(self, exc):
        self._exception = exc
        self._event.set()


class SimulatedRobot:
    """Thread-driven robot model updated at ``rate_hz``."""

    def __init__(
        self,
        *,
        home_joints,
        home_tcp=((450.0, 0.0, 600.0), (180.0, 0.0, 0.0)),
        time_scale=1.0,
        rate_hz=100.0,
        joint_noise_deg=0.0,
        tcp_noise_mm=0.0,
        seed=None,
    ):
        self.time_scale = max(0.01, float(time_scale))
        self.period = 1.0 / float(rate_hz)
        self.joint_noise_deg = float(joint_noise_deg)
        self.tcp_noise_mm = float(tcp_noise_mm)
        self._rng = random.Random(seed)
        self._lock = threading.Lock()
        self._joints = [float(v) for v in home_joints]
        self._pos = [float(v) for v in home_tcp[0]]
        self._rot = [float(v) for v in home_tcp[1]]
        self._poses = []  # (joints, pos, rot)
        self.register_pose(home_joints, home_tcp[0], home_tcp[1])
        self._motion = None
        self._jog = [0.0] * 7
        self._jog_linear = [0.0] * 3  # mm/s in BASE; joints follow via the model's IK
        self._chain = None  # nominal KR810 model, loaded on first Cartesian motion
        self._chain_failed = False
        self.jogging_frame = 0  # WORLD until SelectJoggingFrame chooses another
        self._thread = None
        self._stop = threading.Event()
        self.outputs = {}
        self.gripper_closed = False
        self.on_state = None  # callable(NormalizedSystemState)
        # Fault injection (offline testing only)
        self.reject_next_motion = False
        self.stall_next_motion = False
        self.service_delay_sec = 0.0
        self.motion_log = []

    # ------------------------------------------------------------------
    def register_pose(self, joints, pos, rot):
        entry = (
            tuple(float(v) for v in joints),
            tuple(float(v) for v in pos),
            tuple(float(v) for v in rot),
        )
        with self._lock:
            self._poses = [p for p in self._poses if p[0] != entry[0]]
            self._poses.append(entry)

    def _pose_for_joints(self, joints):
        for pose in self._poses:
            if max(abs(a - b) for a, b in zip(pose[0], joints)) <= 1e-3:
                return pose
        return None

    def _pose_for_tcp(self, pos, rot):
        for pose in self._poses:
            if max(abs(a - b) for a, b in zip(pose[1], pos)) <= 0.5 and max(
                abs(_wrap_deg(a - b)) for a, b in zip(pose[2], rot)
            ) <= 0.5:
                return pose
        return None

    def _joints_for_translation(self, joints, delta_mm):
        """Joints after translating the flange by ``delta_mm`` (BASE), orientation
        held, from the nominal model's IK; None if the model cannot follow.

        Simulation only: lets the joints (and so the 3D model) follow Cartesian
        motion that has no registered pose. Caller holds ``_lock``.
        """
        if self._chain is None and not self._chain_failed:
            try:
                self._chain = load_kr810_chain()
            except Exception:
                self._chain_failed = True
        if self._chain is None:
            return None
        q = np.radians(joints)
        target = self._chain.forward(q)
        target[:3, 3] += np.asarray(delta_mm, dtype=float) / 1000.0
        result = solve_ik(self._chain, target, q)
        if not (result.converged and result.within_limits):
            return None
        return [float(v) for v in np.degrees(result.q)]

    # ------------------------------------------------------------------
    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True, name="sim-robot")
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)

    def snapshot(self):
        with self._lock:
            return list(self._joints), list(self._pos), list(self._rot)

    def measured(self):
        """Joint/TCP feedback with optional sensor noise."""
        joints, pos, rot = self.snapshot()
        if self.joint_noise_deg > 0.0:
            joints = [v + self._rng.gauss(0.0, self.joint_noise_deg) for v in joints]
        if self.tcp_noise_mm > 0.0:
            pos = [v + self._rng.gauss(0.0, self.tcp_noise_mm) for v in pos]
        return joints, pos, rot

    def busy(self):
        with self._lock:
            return self._motion is not None

    # ------------------------------------------------------------------
    def command_move_joint(self, request):
        future = SimFuture()
        target = [float(v) for v in request.jsconf]
        speed = max(0.1, float(request.tvalue))  # deg/s (TT_VEL)
        with self._lock:
            self.motion_log.append(("move_joint", tuple(target), speed))
            if self.reject_next_motion:
                self.reject_next_motion = False
                future.set_result(False)
                return future
            pose = self._pose_for_joints(target)
            distance = max(abs(a - b) for a, b in zip(target, self._joints))
            tcp_target = (list(pose[1]), list(pose[2])) if pose else None
            self._queue_motion("joint", target, tcp_target, distance / speed, future)
        return future

    def command_move_linear(self, request):
        future = SimFuture()
        pos = [float(v) for v in request.pos]
        rot = [float(v) for v in request.rot]
        speed = max(0.1, float(request.tvalue))  # mm/s (TT_VEL)
        with self._lock:
            self.motion_log.append(("move_linear", tuple(pos), tuple(rot), speed))
            if self.reject_next_motion:
                self.reject_next_motion = False
                future.set_result(False)
                return future
            pose = self._pose_for_tcp(pos, rot)
            distance = math.sqrt(sum((a - b) ** 2 for a, b in zip(pos, self._pos)))
            if pose:
                joints_target = list(pose[0])  # taught pose: exact registered joints
            else:  # e.g. an XYZ step: joints follow the translation via IK
                joints_target = self._joints_for_translation(
                    self._joints, [a - b for a, b in zip(pos, self._pos)]
                )
            self._queue_motion("linear", joints_target, (pos, rot), distance / speed, future)
        return future

    def _queue_motion(self, kind, joints_target, tcp_target, duration, future):
        if self.stall_next_motion:
            # The controller accepts the command but the robot never moves
            # (e.g. protective stop). The service still answers.
            self.stall_next_motion = False
            future.set_result(True)
            return
        self._motion = _Motion(kind, joints_target, tcp_target, duration / self.time_scale, future)

    def set_jog_linear(self, vel):
        with self._lock:
            self._jog_linear = [float(v) for v in vel]

    def set_jog(self, jsvel):
        with self._lock:
            self._jog = [float(v) for v in jsvel]

    def set_output(self, index, value):
        with self._lock:
            self.outputs[int(index)] = int(value)
            if int(value) == 1 and int(index) == 1:
                self.gripper_closed = True
            if int(value) == 1 and int(index) == 2:
                self.gripper_closed = False

    # ------------------------------------------------------------------
    def _run(self):
        last = time.monotonic()
        while not self._stop.is_set():
            now = time.monotonic()
            dt = now - last
            last = now
            finished = None
            with self._lock:
                motion = self._motion
                if motion is not None:
                    if motion.started is None:
                        motion.started = now
                        motion.joints_start = list(self._joints)
                        motion.tcp_start = (list(self._pos), list(self._rot))
                    s = min(1.0, (now - motion.started) / motion.duration)
                    if motion.joints_target is not None:
                        self._joints = [
                            a + (b - a) * s for a, b in zip(motion.joints_start, motion.joints_target)
                        ]
                    if motion.tcp_target is not None:
                        start_pos, start_rot = motion.tcp_start
                        target_pos, target_rot = motion.tcp_target
                        self._pos = [a + (b - a) * s for a, b in zip(start_pos, target_pos)]
                        self._rot = [
                            a + _wrap_deg(b - a) * s for a, b in zip(start_rot, target_rot)
                        ]
                    if s >= 1.0:
                        if motion.joints_target is not None:
                            self._joints = list(motion.joints_target)
                        if motion.tcp_target is not None:
                            self._pos = list(motion.tcp_target[0])
                            self._rot = list(motion.tcp_target[1])
                        self._motion = None
                        finished = motion
                elif any(self._jog):
                    self._joints = [
                        j + v * dt * self.time_scale for j, v in zip(self._joints, self._jog)
                    ]
                elif any(self._jog_linear):
                    delta = [v * dt * self.time_scale for v in self._jog_linear]
                    joints = self._joints_for_translation(self._joints, delta)
                    if joints is not None:  # the model cannot follow: the TCP stays (like a stop)
                        self._joints = joints
                        self._pos = [p + d for p, d in zip(self._pos, delta)]
            if finished is not None:
                delay = self.service_delay_sec / self.time_scale
                if delay > 0:
                    threading.Timer(delay, finished.future.set_result, args=(True,)).start()
                else:
                    finished.future.set_result(True)
            callback = self.on_state
            if callable(callback):
                joints, pos, rot = self.measured()
                callback(
                    NormalizedSystemState(
                        sensed_joints_deg=tuple(joints),
                        tcp_position=tuple(pos),
                        tcp_orientation=tuple(rot),
                        robot_state="SIMULATED",
                        robot_mode="OFFLINE",
                    )
                )
            self._stop.wait(self.period)


class SimulatedKord:
    """Direct realtime feedback adapter backed by :class:`SimulatedRobot`."""

    def __init__(self, robot, *, on_sample=None, rate_hz=100.0, master_speed_pct=100.0):
        self.robot = robot
        self.on_sample = on_sample
        self.period = 1.0 / float(rate_hz)
        self.master_speed_pct = float(master_speed_pct)
        self.last_error = ""
        self.last_sample_monotonic = 0.0
        self.joints_deg = None
        self.dropout = False  # fault injection: stop streaming samples
        self._thread = None
        self._stop = threading.Event()

    def ensure_started(self, force=False):
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True, name="sim-kord")
        self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            if not self.dropout:
                joints, _pos, _rot = self.robot.measured()
                now = time.monotonic()
                self.joints_deg = list(joints)
                self.last_sample_monotonic = now
                if callable(self.on_sample):
                    self.on_sample(list(joints), self.master_speed_pct, now)
            self._stop.wait(self.period)

    def live(self, max_age_sec=0.75):
        return (
            not self.dropout
            and self.last_sample_monotonic > 0.0
            and time.monotonic() - self.last_sample_monotonic <= float(max_age_sec)
        )

    def wait_for_feedback(self, timeout_sec=5.0):
        self.ensure_started(force=True)
        deadline = time.monotonic() + float(timeout_sec)
        while time.monotonic() < deadline:
            if self.live():
                return True
            time.sleep(0.02)
        return self.live()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)


class _SimServiceClient:
    def __init__(self, handler, available=True):
        self._handler = handler
        self.available = available
        self.requests = []

    def wait_for_service(self, timeout_sec=1.0):
        return bool(self.available)

    def call_async(self, request):
        self.requests.append(request)
        return self._handler(request)


class SimulatedMotionAdapter:
    """Same interface as ``ros.services.RosMotionServiceAdapter``."""

    def __init__(self, robot):
        self.move_joint_client = _SimServiceClient(robot.command_move_joint)
        self.move_linear_client = _SimServiceClient(robot.command_move_linear)

    def move_joint_request(self, target_joints_deg, speed_deg_s):
        return build_move_joint_request(SimpleNamespace, target_joints_deg, speed_deg_s)

    def move_linear_request(self, position_mm, orientation_deg, speed_mm_s):
        return build_move_linear_request(SimpleNamespace, position_mm, orientation_deg, speed_mm_s)


class SimulatedJogFrameClient(_SimServiceClient):
    """SelectJoggingFrame stand-in: accepts WORLD/BASE/TCP and records the choice."""

    def __init__(self, robot):
        def handler(request):
            future = SimFuture()
            ok = int(getattr(request, "ref", -1)) in (0, 1, 2)
            if ok:
                robot.jogging_frame = int(request.ref)
            future.set_result(ok)
            return future

        super().__init__(handler)


class SimulatedGripperClient(_SimServiceClient):
    def __init__(self, robot):
        def handler(request):
            robot.set_output(request.index, request.value)
            future = SimFuture()
            future.set_result(True)
            return future

        super().__init__(handler)


# ----------------------------------------------------------------------
# In-memory MQTT
# ----------------------------------------------------------------------
class LoopbackBroker:
    """Thread-safe in-memory broker: exact-topic routing, retained messages."""

    def __init__(self):
        self._lock = threading.Lock()
        self._clients = []
        self._retained = {}
        self.log = []  # (wall_time, client_id, topic, payload, retain)
        self._queue = queue.Queue()
        self._dispatcher = threading.Thread(target=self._dispatch, daemon=True, name="loopback-mqtt")
        self._dispatcher.start()

    def client(self, client_id):
        client = LoopbackTransport(self, client_id)
        with self._lock:
            self._clients.append(client)
        return client

    def publish(self, client_id, topic, payload, retain=False):
        if isinstance(payload, (dict, list)):
            body = json.dumps(payload).encode()
        elif isinstance(payload, str):
            body = payload.encode()
        else:
            body = bytes(payload)
        with self._lock:
            self.log.append((time.time(), client_id, str(topic), body, bool(retain)))
            if retain:
                self._retained[str(topic)] = body
        self._queue.put((str(topic), body))
        return True

    def _dispatch(self):
        while True:
            topic, body = self._queue.get()
            with self._lock:
                targets = [c for c in self._clients if c.connected and topic in c.subscriptions]
            for client in targets:
                client._deliver(topic, body, False)

    def deliver_retained(self, client, topics):
        with self._lock:
            items = [(t, self._retained[t]) for t in topics if t in self._retained]
        for topic, body in items:
            client._deliver(topic, body, True)

    def messages(self, topic=None):
        with self._lock:
            return [m for m in self.log if topic is None or m[2] == topic]


class LoopbackTransport:
    """Same interface as ``mqtt.transport.MqttTransport``."""

    def __init__(self, broker, client_id):
        self.broker = broker
        self.client_id = client_id
        self.host = "loopback"
        self.port = 0
        self.subscriptions = ()
        self.connected = False
        self.last_error = ""
        self._callbacks = {}

    @property
    def client(self):
        return self if self.connected else None

    def set_callbacks(self, *, on_connect=None, on_disconnect=None, on_message=None):
        self._callbacks = {"connect": on_connect, "disconnect": on_disconnect, "message": on_message}

    def set_subscriptions(self, subscriptions):
        new = tuple(dict.fromkeys(str(t) for t in subscriptions))
        added = [t for t in new if t not in self.subscriptions]
        self.subscriptions = new
        if self.connected and added:
            self.broker.deliver_retained(self, added)
        return True

    def start(self):
        self.connected = True
        callback = self._callbacks.get("connect")
        if callable(callback):
            callback(0)
        self.broker.deliver_retained(self, self.subscriptions)
        return True

    def stop(self):
        self.connected = False
        callback = self._callbacks.get("disconnect")
        if callable(callback):
            callback(0)

    def publish(self, topic, payload, *, qos=None, retain=False):
        if not self.connected:
            return False
        return self.broker.publish(self.client_id, topic, payload, retain=retain)

    def _deliver(self, topic, body, retained):
        callback = self._callbacks.get("message")
        if callable(callback):
            callback(topic, body, retained)


class SimulatedCell:
    """ESP32 detection + conveyor emulator for the lab MASTER flow.

    When the application is armed (``WAIT_CONVOFF``) the cell "detects" an
    object after ``trigger_delay_sec`` and publishes the configured trigger
    once per job. A completion message on the configured done topic resumes
    the conveyor. Every event is time-stamped for latency analysis.
    """

    def __init__(self, broker, app, *, trigger_delay_sec=1.0, auto=True):
        self.app = app
        self.trigger_delay_sec = float(trigger_delay_sec)
        self.auto = bool(auto)
        self.transport = broker.client("sim_cell")
        self.transport.set_callbacks(on_message=self._on_message)
        self.conveyor_running = True
        self.events = []  # (wall_time, event, detail)
        self._triggered_jobs = set()
        self._stop = threading.Event()
        self._thread = None
        self._refresh_subscriptions()
        self.transport.start()

    def _route(self):
        return self.app.get_mqtt_flow_config()

    def _refresh_subscriptions(self):
        self.transport.set_subscriptions((self._route().done_topic,))

    def start(self):
        if self._thread is None or not self._thread.is_alive():
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, daemon=True, name="sim-cell")
            self._thread.start()

    def stop(self):
        self._stop.set()

    def trigger(self, retained=False):
        route = self._route()
        self.conveyor_running = False
        self.events.append((time.time(), "trigger_published", route.trigger_payload))
        return self.transport.publish(route.trigger_topic, route.trigger_payload, retain=retained)

    def _run(self):
        while not self._stop.is_set():
            self._refresh_subscriptions()
            snapshot = self.app.mqtt_workflow.snapshot()
            job = snapshot["mqtt_flow_job_id"]
            if (
                self.auto
                and snapshot["mqtt_flow_state"] == "WAIT_CONVOFF"
                and job
                and job not in self._triggered_jobs
            ):
                self._triggered_jobs.add(job)
                self.events.append((time.time(), "object_detected", job))
                if not self._stop.wait(self.trigger_delay_sec):
                    self.trigger()
            self._stop.wait(0.05)

    def _on_message(self, topic, body, retained):
        route = self._route()
        text = body.decode(errors="replace").strip() if isinstance(body, bytes) else str(body)
        if topic == route.done_topic and text.upper() == route.done_payload.upper() and not retained:
            self.conveyor_running = True
            self.events.append((time.time(), "completion_received", text))
