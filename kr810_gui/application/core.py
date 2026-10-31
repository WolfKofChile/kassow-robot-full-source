"""Hardware-independent KR810 application core.

``RobotApplication`` owns every application decision: software gates (APP
ENABLE, remote commands), manual commands, the pick/place cycle with its
preflight, the explicit process state machine, the MQTT trigger/completion
workflow, status aggregation and realtime-feedback fusion.

It talks to hardware only through injected objects:

* ``kord``            - direct realtime feedback (``kord/realtime.py`` or a simulation)
* ``ros_motion``      - MoveJoint/MoveLinear clients and request builders
* ``gripper_client``  - digital-output service client
* ``mqtt_transport``  - broker transport (Paho or in-memory loopback)
* ``_publish_jog_velocities(jsvel)`` - implemented by the hardware binding

``ros_node.RosNode`` binds it to ROS 2 + the real robot.
``offline.backend.OfflineBackend`` binds the *same* logic to a
simulated robot, so offline tests exercise production workflow code.

Semantics preserved from the original RosNode:

* A MoveJoint/MoveLinear service response is not proof of arrival; the motion
  controller additionally requires realtime physical feedback.
* ABORT TASK is a software sequence abort, not a safety-rated stop, and does
  not cancel motion already accepted by the robot controller.
* APP ENABLE is a software command gate only.
"""

import threading
import time
from typing import Tuple

from ..mqtt.flow_config import MqttFlowConfigError, validate_flow_config
from ..mqtt.protocol import parse_payload
from ..robot.gripper import GripperController
from ..robot.motion import MotionController
from ..ros.state import normalize_joint_positions, normalize_system_state, ordered_joint_positions
from ..runtime.mqtt_flow_config import MqttFlowConfigRepository
from ..settings.gripper import GRIP_OUTPUT_INDEX, RELEASE_OUTPUT_INDEX
from ..settings.motion import (
    DEFAULT_MOTION_RATE,
    DEFAULT_PHASE1_CARTESIAN_SPEED_MM_S,
    HOME_JOINTS_DEG,
    JOG_DEADMAN_SEC,
    MAX_PHASE1_CARTESIAN_SPEED_MM_S,
    MOTION_ARRIVAL_TIMEOUT_SEC,
    MOTION_TOLERANCE_DEG,
    START_POSE_TOLERANCE_DEG,
    STATE_STALE_SEC,
)
from ..settings.mqtt import (
    MQTT_CONVOFF_TIMEOUT_SEC,
    MQTT_HOST,
    MQTT_PORT,
    MQTT_PREFIX,
    MQTT_QOS,
    MQTT_USERNAME,
)
from ..settings.ros import SYSTEM_STATE_TOPIC
from ..settings.runtime import TELEMETRY_DIR, TELEMETRY_ENABLED, TELEMETRY_SAMPLE_HZ
from ..settings.ui import JOINT_UI_UPDATE_HZ
from ..tasks.pick_place import PickPlaceTask, check_start_pose
from ..telemetry import CycleRecorder, NullRecorder, RecordingGripper, RecordingMotion
from ..telemetry.analysis import recent_cycles
from .mqtt_workflow import MqttWorkflow
from .process_state import ProcessStateTracker, start_blocked
from .status_publisher import StatusPublishPolicy


class RobotApplication:
    """Application logic shared by the ROS node and the offline backend.

    Subclasses call :meth:`_init_application` from their constructor and
    implement :meth:`_publish_jog_velocities`.
    """

    backend_name = "ROS 2"

    # ------------------------------------------------------------------
    # Construction
    # ------------------------------------------------------------------
    def _init_application(
        self,
        *,
        kord,
        ros_motion,
        gripper_client,
        gripper_request_factory,
        mqtt_transport,
        mqtt_flow_repository=None,
        telemetry=None,
    ):
        self.gui = None
        # Read-only cycle telemetry (see telemetry/recorder.py).
        if telemetry is None:
            telemetry = (
                CycleRecorder(TELEMETRY_DIR, sample_hz=TELEMETRY_SAMPLE_HZ)
                if TELEMETRY_ENABLED
                else NullRecorder()
            )
        self.telemetry = telemetry
        self.current_joint = [0.0] * 7
        self._state_lock = threading.Lock()
        self._last_state_monotonic = 0.0
        self._last_system_state_monotonic = 0.0
        self._last_joint_state_monotonic = 0.0
        self._last_kord_joint_monotonic = 0.0
        self._last_system_joint = [0.0] * 7
        self._current_tcp_pos = [0.0, 0.0, 0.0]
        self._current_tcp_rot = [0.0, 0.0, 0.0]
        self._joint_source = SYSTEM_STATE_TOPIC
        self._master_speed_pct = None
        self._robot_state = "Unknown"
        self._robot_mode = "Unknown"
        self._last_status_emit = 0.0
        self._last_joint_emit = 0.0

        self._motion_lock = threading.Lock()
        self._motion_busy = False
        self._task_abort = threading.Event()
        self._task_thread = None

        # Explicit process state machine (see application/process_state.py).
        self.process_state = ProcessStateTracker()

        self._gripper_lock = threading.Lock()
        self._gripper_busy = False
        self.gripper_feedback_checker = None

        # Software gating only; not robot safety enable/disable.
        self.app_enabled = False
        self.remote_enabled = False

        self.jog_joint_id = None
        self.jog_velocity = 0.0
        self._jog_keepalive_monotonic = 0.0

        self.kord = kord
        self.ros_motion = ros_motion
        self.move_client = ros_motion.move_joint_client
        self.move_linear_client = ros_motion.move_linear_client
        self.gripper_client = gripper_client

        self.motion_controller = MotionController(
            ros_motion=self.ros_motion,
            kord=self.kord,
            enabled=lambda: self.app_enabled,
            aborted=self._task_abort.is_set,
            state_fresh=self._state_is_fresh,
            joint_state_fresh=self._joint_state_is_fresh,
            get_joints=self.get_current_joint,
            get_tcp_pose=self.get_current_tcp_pose,
            motion_lock=self._motion_lock,
            set_busy=self._set_motion_busy,
            log=self._gui_log,
            master_speed=self._get_master_speed,
        )
        self.gripper_controller = GripperController(
            client=self.gripper_client,
            request_factory=gripper_request_factory,
            enabled=lambda: self.app_enabled,
            aborted=self._task_abort.is_set,
            gripper_lock=self._gripper_lock,
            feedback_checker=lambda action: (
                self.gripper_feedback_checker(action)
                if callable(self.gripper_feedback_checker)
                else None
            ),
            feedback_available=lambda: callable(self.gripper_feedback_checker),
            set_busy=self._set_gripper_busy,
        )

        # MQTT trigger/completion workflow (see application/mqtt_workflow.py).
        self.mqtt_workflow = MqttWorkflow()
        self._mqtt_flow_monitor_thread = None
        self._status_policy = StatusPublishPolicy(heartbeat_sec=1.0)

        # Operator-selectable trigger/completion route (default MASTER=CONVOFF
        # -> robot -> MASTER=CONVON). Loaded from runtime data, never source.
        self.mqtt_flow_repository = mqtt_flow_repository or MqttFlowConfigRepository()
        self.mqtt_flow_config = self.mqtt_flow_repository.load()
        self._mqtt_flow_config_notice = self.mqtt_flow_repository.last_error

        self.mqtt_connected = False
        self.mqtt_transport = mqtt_transport
        self.mqtt = None  # Compatibility alias for callers that inspect the Paho client.
        self._init_mqtt()

    # ------------------------------------------------------------------
    # Hardware binding hooks
    # ------------------------------------------------------------------
    def _publish_jog_velocities(self, jsvel):  # pragma: no cover - abstract
        raise NotImplementedError

    def _log_warning(self, text):
        self._gui_log(text)

    # ------------------------------------------------------------------
    # GUI bridge (Qt signals keep worker callbacks off the GUI thread)
    # ------------------------------------------------------------------
    def set_gui(self, gui):
        self.gui = gui
        if self._mqtt_flow_config_notice:
            self._gui_log(self._mqtt_flow_config_notice)
            self._mqtt_flow_config_notice = ""
        self._gui_log(f"MQTT route: {self.mqtt_flow_config.describe()}")
        self._emit_status(force=True)

        # Direct KORD heartbeat is the primary source for J1..J7 and
        # 3D animation. Start it immediately after the GUI is attached.
        self._ensure_realtime_joint_bridge(force=True)

    def _gui_log(self, text):
        gui = getattr(self, "gui", None)
        if gui is not None:
            gui.log_signal.emit(str(text))

    def _gui_completed(self, text):
        if self.gui is not None:
            self.gui.completed_signal.emit(str(text))

    def _set_motion_busy(self, busy):
        self._motion_busy = bool(busy)
        self._emit_status(force=True)

    def _set_gripper_busy(self, busy):
        self._gripper_busy = bool(busy)
        self._emit_status(force=True)

    def _get_master_speed(self):
        with self._state_lock:
            return self._master_speed_pct

    def _gui_remote_command(self, payload):
        if self.gui is not None:
            self.gui.remote_command_signal.emit(payload)

    # ------------------------------------------------------------------
    # Realtime joint feedback
    # ------------------------------------------------------------------
    def _ensure_realtime_joint_bridge(self, force=False):
        self.kord.ensure_started(force=force)

    def _on_kord_sample(self, joints, master_speed_pct, received_at):
        with self._state_lock:
            self.current_joint = list(joints)
            self._last_kord_joint_monotonic = float(received_at)
            self._last_state_monotonic = float(received_at)
            self._joint_source = "KORD direct"
            if master_speed_pct is not None:
                self._master_speed_pct = float(master_speed_pct)
            tcp_pos = list(self._current_tcp_pos)
            tcp_rot = list(self._current_tcp_rot)
        self.telemetry.sample(joints, tcp_pos, tcp_rot)
        self._emit_joint_ui_if_due()
        self._emit_status()

    def kord_feedback_live(self, max_age_sec=0.75):
        return self.kord.live(max_age_sec=max_age_sec)

    def wait_for_kord_feedback(self, timeout_sec=5.0):
        return self.kord.wait_for_feedback(timeout_sec=timeout_sec)

    def _emit_joint_ui_if_due(self):
        now = time.monotonic()
        joint_period = 1.0 / max(1.0, JOINT_UI_UPDATE_HZ)
        if self.gui is not None and now - self._last_joint_emit >= joint_period:
            self._last_joint_emit = now
            self.gui.joint_update_signal.emit(self.get_current_joint())

    @staticmethod
    def _ordered_joint_state(msg):
        return ordered_joint_positions(msg.position, msg.name)

    def joint_state_callback(self, msg):
        ordered = self._ordered_joint_state(msg)
        if ordered is None:
            return

        # sensor_msgs/JointState convention is radians, but an earlier local
        # bridge version emitted degrees.  Compare with the latest Kassow
        # SystemState when possible and automatically choose the matching unit.
        with self._state_lock:
            reference = list(self._last_system_joint)
            have_reference = self._last_system_state_monotonic > 0.0

        joints_deg = normalize_joint_positions(
            ordered, reference_deg=reference if have_reference else None
        )

        now = time.monotonic()
        with self._state_lock:
            self._last_joint_state_monotonic = now
            # Direct KORD feedback has priority when it is alive.
            if now - self._last_kord_joint_monotonic > 0.35:
                self.current_joint = list(joints_deg[:7])
                self._last_state_monotonic = now
                self._joint_source = "/joint_states"
        self._emit_joint_ui_if_due()

    def state_callback(self, msg):
        self._ingest_system_state(normalize_system_state(msg))

    def _ingest_system_state(self, normalized):
        now = time.monotonic()
        sensed = list(normalized.sensed_joints_deg)
        if len(sensed) >= 7:
            tcp_pos = list(normalized.tcp_position)
            tcp_rot = list(normalized.tcp_orientation)
            with self._state_lock:
                self._last_system_joint = sensed[:7]
                self._last_system_state_monotonic = now
                self._robot_state = normalized.robot_state
                self._robot_mode = normalized.robot_mode
                if len(tcp_pos) == 3:
                    self._current_tcp_pos = tcp_pos
                if len(tcp_rot) == 3:
                    self._current_tcp_rot = tcp_rot

                # Prefer a recent KORD /joint_states stream for animation.
                # If it is absent/stale, SystemState sensed_pos remains the
                # realtime source exactly as in previous versions.
                if (
                    now - self._last_kord_joint_monotonic > 0.35
                    and now - self._last_joint_state_monotonic > 0.75
                ):
                    self.current_joint = sensed[:7]
                    self._last_state_monotonic = now
                    self._joint_source = SYSTEM_STATE_TOPIC

            self._emit_joint_ui_if_due()

        self._emit_status()

    def get_current_joint(self):
        with self._state_lock:
            return list(self.current_joint)

    def has_fresh_state(self):
        return self._state_is_fresh()

    def _state_is_fresh(self):
        # Robot connectivity/safety status comes from Kassow SystemState.
        last = self._last_system_state_monotonic
        return last > 0.0 and time.monotonic() - last <= STATE_STALE_SEC

    def _joint_state_is_fresh(self):
        last = self._last_state_monotonic
        return last > 0.0 and time.monotonic() - last <= STATE_STALE_SEC

    def get_current_tcp_pose(self):
        with self._state_lock:
            if not self._state_is_fresh():
                return None
            return {
                "pos": list(self._current_tcp_pos),
                "rot": list(self._current_tcp_rot),
            }

    # ------------------------------------------------------------------
    # Process state
    # ------------------------------------------------------------------
    @property
    def motion_busy(self):
        return self._motion_busy

    @property
    def gripper_busy(self):
        return self._gripper_busy

    def _set_process_state(self, state, step="", error=""):
        result = self.process_state.set(state, step, error)
        if not result.applied:
            self._gui_log(f"State machine: {result.reason}")
            return False
        if result.changed:
            self._emit_status(force=True)
        return True

    def _process_snapshot(self):
        return self.process_state.snapshot()

    # ------------------------------------------------------------------
    # Status
    # ------------------------------------------------------------------
    def _status_dict(self):
        process = self._process_snapshot()
        now = time.monotonic()
        with self._state_lock:
            robot_state = self._robot_state
            robot_mode = self._robot_mode
            joint_source = self._joint_source
            last_system = self._last_system_state_monotonic
            last_joint = self._last_state_monotonic
            tcp_pos = list(self._current_tcp_pos)
            tcp_rot = list(self._current_tcp_rot)
            master_speed = self._master_speed_pct
        return {
            "backend": self.backend_name,
            "robot_connected": self._state_is_fresh() or self._joint_state_is_fresh(),
            "ros": "Running",
            "robot_state": robot_state,
            "robot_mode": robot_mode,
            "motion_busy": self._motion_busy,
            "gripper_busy": self._gripper_busy,
            "app_enabled": self.app_enabled,
            "remote_enabled": self.remote_enabled,
            "mqtt_connected": self.mqtt_connected,
            **self._mqtt_flow_snapshot(),
            "mqtt_route": self.mqtt_flow_config.to_dict(),
            "joint_source": joint_source,
            "system_state_age": (now - last_system) if last_system else None,
            "joint_feedback_age": (now - last_joint) if last_joint else None,
            "tcp_pos": tcp_pos,
            "tcp_rot": tcp_rot,
            "master_speed_pct": master_speed,
            "kord_live": self.kord_feedback_live(),
            **process,
        }

    def _emit_status(self, force=False):
        now = time.monotonic()
        if not force and now - self._last_status_emit < 0.2:
            return
        self._last_status_emit = now
        status = self._status_dict()
        if self.gui is not None:
            self.gui.status_signal.emit(status)
        # Broker: publish on meaningful change or 1 Hz heartbeat (retained).
        if self._status_policy.should_publish(status):
            self._mqtt_publish("status", status, retain=True)

    # ------------------------------------------------------------------
    # Software enable / reset / abort
    # ------------------------------------------------------------------
    def set_app_enabled(self, enabled):
        self.app_enabled = bool(enabled)
        self._gui_log(
            "Application motion commands ENABLED"
            if self.app_enabled
            else "Application motion commands DISABLED"
        )
        if not self.app_enabled:
            self.stop_jog()
            self.request_abort()
        self._emit_status(force=True)

    def set_remote_enabled(self, enabled):
        self.remote_enabled = bool(enabled)
        self._gui_log(
            "Remote MQTT commands ENABLED"
            if self.remote_enabled
            else "Remote MQTT commands DISABLED"
        )
        self._emit_status(force=True)

    def reset_task(self):
        if self._motion_busy or self._gripper_busy:
            self._gui_log("Cannot reset while robot/gripper activity is still active")
            return False
        if self._task_thread_active():
            self._gui_log("Cannot reset while a task thread is still active")
            return False
        # An armed (waiting) EXPORT/IMPORT is cancelled by RESET so the cell
        # cannot start later from a process the operator believes is reset.
        self.cancel_mqtt_process("operator_reset", update_process_state=False)
        self._task_abort.clear()
        if self.process_state.reset("Ready").changed:
            self._emit_status(force=True)
        self._gui_log("Task state reset -> IDLE")
        return True

    def request_abort(self):
        self._task_abort.set()
        self.cancel_mqtt_process("operator_abort")
        self.stop_jog()
        if self._task_thread_active():
            self._set_process_state(
                "ABORT_REQUESTED",
                "Blocking all next sequence steps; current accepted motion may continue",
            )
        self._gui_log(
            "ABORT TASK requested: next task steps are blocked. "
            "This is not a safety stop for an already accepted MoveJoint."
        )
        self._mqtt_publish("status", {"task": "abort_requested"})
        return True

    def _task_thread_active(self):
        thread = self._task_thread
        return thread is not None and thread.is_alive()

    def _begin_manual_command(self, name):
        """Gate a manual (non-sequence) command.

        A manual command must never clear an ABORT requested for a running
        sequence task. While a task thread is alive the command is rejected;
        otherwise a stale abort flag from a finished task is cleared.
        """
        if self._task_thread_active():
            self._gui_log(f"{name} rejected: a sequence task is active (ABORT/RESET first)")
            return False
        self._task_abort.clear()
        return True

    # ------------------------------------------------------------------
    # Jog
    # ------------------------------------------------------------------
    def publish_jog(self):
        joint = self.jog_joint_id
        if joint is None:
            return
        # Dead-man: the GUI refreshes the keep-alive while the button is held.
        # A missed release, a frozen GUI or a lost focus stops the jog.
        if time.monotonic() - self._jog_keepalive_monotonic > JOG_DEADMAN_SEC:
            self.stop_jog()
            self._gui_log(f"Jog J{joint + 1} stopped: no keep-alive for {JOG_DEADMAN_SEC:.1f} s (dead-man)")
            return
        jsvel = [0.0] * 7
        jsvel[joint] = float(self.jog_velocity)
        self._publish_jog_velocities(jsvel)

    def jog_joint(self, joint, velocity):
        if not self.app_enabled:
            self._gui_log("Jog rejected: APP is disabled")
            return
        if self._motion_busy:
            self._gui_log("Jog rejected: robot motion command is active")
            return
        if not 0 <= int(joint) < 7:
            return
        self._jog_keepalive_monotonic = time.monotonic()
        self.jog_joint_id = int(joint)
        self.jog_velocity = float(velocity)
        self._gui_log(f"Jog J{joint + 1}: {velocity}")

    def jog_keepalive(self, joint):
        """Refresh the jog dead-man while the operator still holds the button."""
        if self.jog_joint_id is not None and int(joint) == self.jog_joint_id:
            self._jog_keepalive_monotonic = time.monotonic()
            return True
        return False

    def stop_jog(self):
        self.jog_joint_id = None
        self.jog_velocity = 0.0
        try:
            self._publish_jog_velocities([0.0] * 7)
        except Exception:
            pass

    # ------------------------------------------------------------------
    # Cartesian XYZ step using MoveLinear
    # ------------------------------------------------------------------
    def _wait_linear_target(self, target_pos, timeout_sec):
        return self.motion_controller.wait_for_linear_arrival(target_pos, timeout_sec)

    def _execute_linear_delta(self, dx_mm, dy_mm, dz_mm, speed_mm_s):
        return self.motion_controller.move_linear_delta(dx_mm, dy_mm, dz_mm, speed_mm_s)

    @staticmethod
    def _wrapped_angle_error_deg(current, target):
        return MotionController.wrapped_angle_error_deg(current, target)

    def _execute_linear_target(
        self,
        target_pos,
        target_rot,
        speed_mm_s,
        name="MoveLinear",
        no_progress_timeout_sec=None,
    ):
        return self.motion_controller.move_linear(
            target_pos,
            target_rot,
            speed_mm_s,
            name,
            no_progress_timeout_sec,
        )

    def move_linear_pose(self, pos, rot, speed_mm_s=DEFAULT_PHASE1_CARTESIAN_SPEED_MM_S, name="MoveLinear"):
        if not self._begin_manual_command(name):
            return False

        def worker():
            ok, reason = self._execute_linear_target(pos, rot, speed_mm_s, name)
            if ok:
                self._gui_log(f"✓ {name}: arrived")
            else:
                self._gui_log(f"✗ {name} failed: {reason}")

        threading.Thread(target=worker, daemon=True, name="move-linear-pose-worker").start()
        return True

    def cartesian_step(self, dx_mm=0.0, dy_mm=0.0, dz_mm=0.0, speed_mm_s=20.0):
        if not self._begin_manual_command("XYZ step"):
            return False

        def worker():
            ok, reason = self._execute_linear_delta(dx_mm, dy_mm, dz_mm, speed_mm_s)
            label = f"XYZ step ({dx_mm:+.1f}, {dy_mm:+.1f}, {dz_mm:+.1f}) mm"
            if ok:
                self._gui_log(f"✓ {label} arrived")
            else:
                self._gui_log(f"✗ {label} failed: {reason}")

        threading.Thread(target=worker, daemon=True, name="cartesian-step-worker").start()
        return True

    # ------------------------------------------------------------------
    # MoveJoint execution with real arrival detection
    # ------------------------------------------------------------------
    @staticmethod
    def _joint_speed_deg_s(value):
        return MotionController.joint_speed_deg_s(value, DEFAULT_MOTION_RATE)

    @staticmethod
    def _wait_future(future, timeout_sec):
        return MotionController.wait_future(future, timeout_sec)

    def reached(self, target, tolerance=MOTION_TOLERANCE_DEG):
        return self.motion_controller.reached(target, tolerance)

    def _wait_motion_settled(self, timeout_sec=15.0):
        return self.motion_controller.wait_until_settled(timeout_sec)

    def wait_target(self, target, timeout_sec=MOTION_ARRIVAL_TIMEOUT_SEC):
        return self.motion_controller.wait_for_arrival(target, timeout_sec)

    def _execute_move(self, target, rate_pct, name="Move") -> Tuple[bool, str]:
        return self.motion_controller.move_joint(target, rate_pct, name)

    def move_point(self, point, speed=DEFAULT_MOTION_RATE, name="Move"):
        if not self._begin_manual_command(name):
            return False

        def worker():
            ok, reason = self._execute_move(list(point), speed, name)
            if ok:
                self._gui_log(f"✓ {name} arrived")
                self._gui_completed(name)
                self._mqtt_publish("completed", {"task": name})
            else:
                self._gui_log(f"✗ {name} failed: {reason}")
                self._mqtt_publish("fault", {"task": name, "reason": reason})

        threading.Thread(target=worker, daemon=True, name=f"{name}-worker").start()
        return True

    def home(self, speed=None):
        if speed is None:
            speed = DEFAULT_MOTION_RATE
            if self.gui is not None:
                speed = self.gui.get_speed()
        speed = self._joint_speed_deg_s(speed)
        self._gui_log(f"HOME: GUI requested joint speed={speed:.1f} deg/s")
        return self.move_point(HOME_JOINTS_DEG, speed, "HOME")

    # ------------------------------------------------------------------
    # Gripper
    # ------------------------------------------------------------------
    def _set_output_blocking(self, index, value):
        return self.gripper_controller.set_output(index, value)

    def _wait_gripper_physical(self, action):
        return self.gripper_controller.wait_for_physical(action)

    def gripper_pulse_blocking(self, index, name):
        return self.gripper_controller.pulse(index, name)

    def _start_gripper(self, index, name):
        if not self._begin_manual_command(f"Gripper {name}"):
            return False

        def worker():
            ok, reason = self.gripper_pulse_blocking(index, name)
            if ok:
                self._gui_log(f"✓ Gripper {name}: {reason}")
            else:
                self._gui_log(f"✗ Gripper {name} failed: {reason}")

        threading.Thread(target=worker, daemon=True, name=f"gripper-{name}").start()
        return True

    def gripper_open(self):
        return self._start_gripper(RELEASE_OUTPUT_INDEX, "OPEN")

    def gripper_close(self):
        return self._start_gripper(GRIP_OUTPUT_INDEX, "CLOSE")

    # ------------------------------------------------------------------
    # Sequences
    # ------------------------------------------------------------------
    def _start_task_thread(self, worker, name):
        if self._task_thread_active():
            self._gui_log(f"{name} rejected: another task is running")
            return False
        if not self.app_enabled:
            self._gui_log(f"{name} rejected: APP is disabled")
            return False
        self._task_abort.clear()
        self._task_thread = threading.Thread(target=worker, daemon=True, name=f"task-{name}")
        self._task_thread.start()
        return True

    def run_ab(self, pointA, pointB, speed, repeat, loop):
        pointA = list(pointA)
        pointB = list(pointB)
        repeat = max(1, int(repeat))

        def worker():
            cycle = 0
            while not self._task_abort.is_set():
                for _ in range(repeat):
                    cycle += 1
                    ok, reason = self._execute_move(pointA, speed, f"Run AB #{cycle} - A")
                    if not ok:
                        self._task_failed("Run AB", reason)
                        return
                    ok, reason = self._execute_move(pointB, speed, f"Run AB #{cycle} - B")
                    if not ok:
                        self._task_failed("Run AB", reason)
                        return
                if not loop:
                    break
            if self._task_abort.is_set():
                self._gui_log("Run AB aborted")
                return
            self._task_completed("Run AB")

        return self._start_task_thread(worker, "Run AB")

    def _preflight(self):
        """Return ``(step, reason)`` of the first failed preflight check, or ``(None, None)``."""
        if not self._state_is_fresh():
            return "PREFLIGHT_STATE", "Kassow /kr/system/state is unavailable/stale before start"
        if not self.wait_for_kord_feedback(timeout_sec=6.0):
            detail = self.kord.last_error or "no direct KORD heartbeat"
            return "PREFLIGHT_KORD", f"direct KORD feedback unavailable: {detail}"
        if not self.move_client.wait_for_service(timeout_sec=2.0):
            return "PREFLIGHT_MOVEJOINT", "MoveJoint service unavailable"
        if not self.move_linear_client.wait_for_service(timeout_sec=2.0):
            return "PREFLIGHT_MOVELINEAR", "MoveLinear service unavailable"
        if not self.gripper_client.wait_for_service(timeout_sec=2.0):
            return "PREFLIGHT_GRIPPER", "gripper service unavailable"
        return None, None

    def check_start_pose(self, direction="A_TO_B", source_approach=None):
        """Cycle start gate: ``(ok, message)``.

        The robot must be within START_POSE_TOLERANCE_DEG (max joint error) of
        HOME or of the source approach pose (A' for A -> B, B' for B -> A).
        """
        if not self._joint_state_is_fresh():
            return False, "no fresh joint feedback; cannot verify the start pose"
        key = str(direction).strip().upper()
        approach_name = "B'" if key in {"B_TO_A", "B2A", "REVERSE", "BA"} else "A'"
        candidates = {"HOME": HOME_JOINTS_DEG}
        if source_approach is not None and len(list(source_approach)) == 7:
            candidates[approach_name] = list(source_approach)
        ok, nearest, error = check_start_pose(
            self.get_current_joint(), candidates, START_POSE_TOLERANCE_DEG
        )
        if ok:
            return True, f"start pose OK: {error:.2f}° from {nearest}"
        names = " or ".join(candidates)
        return False, (
            f"robot is not at a known start pose: {error:.1f}° from {nearest} "
            f"(limit {START_POSE_TOLERANCE_DEG:.1f}°). Move to {names} first."
        )

    def run_phase1_pick_place(
        self,
        point_a,
        point_b,
        speed,
        point_a_tcp=None,
        point_b_tcp=None,
        point_a_prime=None,
        point_b_prime=None,
        point_a_prime_tcp=None,
        point_b_prime_tcp=None,
        cartesian_speed_mm_s=DEFAULT_PHASE1_CARTESIAN_SPEED_MM_S,
        direction="A_TO_B",
    ):
        points = {
            "A": {"joints": point_a, "tcp": point_a_tcp},
            "A'": {"joints": point_a_prime, "tcp": point_a_prime_tcp},
            "B": {"joints": point_b, "tcp": point_b_tcp},
            "B'": {"joints": point_b_prime, "tcp": point_b_prime_tcp},
        }
        joint_speed = self._joint_speed_deg_s(speed)
        linear_speed = max(
            1.0,
            min(float(MAX_PHASE1_CARTESIAN_SPEED_MM_S), float(cartesian_speed_mm_s)),
        )

        def on_event(event):
            if event.kind == "step_changed":
                self._set_process_state(event.step, event.message)
                self.telemetry.event("step", step=event.step, message=event.message)
            elif event.kind == "action_completed":
                self._gui_log(event.message)

        task = PickPlaceTask(
            RecordingMotion(
                self.motion_controller,
                self.telemetry,
                get_joints=self.get_current_joint,
                get_tcp_pose=self.get_current_tcp_pose,
            ),
            RecordingGripper(self.gripper_controller, self.telemetry),
            HOME_JOINTS_DEG,
            aborted=self._task_abort.is_set,
            on_event=on_event,
        )
        try:
            route = task.prepare(points, direction, joint_speed, linear_speed)
        except (TypeError, ValueError) as exc:
            self._gui_log(f"Phase 1 rejected: {exc}")
            return False

        if not self.app_enabled:
            self._gui_log("Phase 1 rejected: APP is disabled")
            return False
        process_state = self._process_snapshot().get("process_state", "IDLE")
        if start_blocked(process_state):
            self._gui_log(
                f"Phase 1 rejected: process state is {process_state}; press RESET TASK first"
            )
            return False
        if self.mqtt_workflow.state.value == "WAIT_CONVOFF":
            # Only the trigger itself may start the armed job (it moves the
            # workflow to ROBOT_TASK first); a manual start would race it.
            self._gui_log("Phase 1 rejected: EXPORT/IMPORT is armed; ABORT or RESET first")
            return False
        ok, detail = self.check_start_pose(direction, route.source_approach.joints_deg)
        if not ok:
            self._gui_log(f"Phase 1 rejected: {detail}")
            return False

        def worker():
            try:
                cycle_worker()
            except Exception as exc:  # never leave the cell in a running state
                reason = f"internal error: {type(exc).__name__}: {exc}"
                self._set_process_state("ERROR", "INTERNAL", reason)
                self._task_failed(route.task_name, reason)
                self.telemetry.end_cycle("failed", "INTERNAL", reason)

        def cycle_worker():
            self._start_cycle_telemetry(route, points)
            self._set_process_state(
                "STARTING",
                f"{route.direction_text} preflight: state + KORD + MoveJoint + MoveLinear + gripper",
            )
            result_step, result_reason = self._preflight()
            if result_step is not None:
                if self._task_abort.is_set():
                    self._set_process_state("ABORTED", result_step, result_reason)
                    self._gui_log(f"{route.task_name} aborted during {result_step}: {result_reason}")
                    self.telemetry.end_cycle("aborted", result_step, result_reason)
                else:
                    self._set_process_state("ERROR", result_step, result_reason)
                    self._task_failed(route.task_name, f"{result_step}: {result_reason}")
                    self.telemetry.end_cycle("failed", result_step, result_reason)
                return

            self._gui_log(
                f"PHASE 1 START — {route.direction_text} HYBRID MOTION: "
                f"1 MoveJoint current->{route.source_approach.name} | "
                f"2 MoveLinear {route.source_approach.name}->{route.source.name}->GRIP->{route.source_approach.name} | "
                f"3 MoveJoint {route.source_approach.name}->{route.destination_approach.name} | "
                f"4 MoveLinear {route.destination_approach.name}->{route.destination.name}->RELEASE->{route.destination_approach.name} | "
                f"5 MoveJoint {route.destination_approach.name}->HOME. "
                f"MoveJoint={route.joint_speed_deg_s:.1f} deg/s, "
                f"MoveLinear={route.linear_speed_mm_s:.1f} mm/s"
            )

            result = task.run_prepared(route)
            if result.status == "completed":
                self._set_process_state(
                    "DONE",
                    f"{route.direction_text} hybrid cycle complete: "
                    "local vertical MoveLinear + long MoveJoint transfer",
                )
                self._task_completed(route.task_name)
            elif result.status == "aborted":
                self._set_process_state("ABORTED", result.step, result.reason)
                self._gui_log(f"{route.task_name} aborted during {result.step}: {result.reason}")
            else:
                self._set_process_state("ERROR", result.step, result.reason)
                self._task_failed(route.task_name, f"{result.step}: {result.reason}")
            # Closed after the completion message so its timestamp is in the cycle.
            self.telemetry.end_cycle(result.status, result.step, result.reason)

        return self._start_task_thread(worker, route.task_name)

    def _start_cycle_telemetry(self, route, points):
        workflow = self.mqtt_workflow.snapshot()
        mqtt_cycle = workflow["mqtt_flow_active"] and workflow["mqtt_flow_state"] == "ROBOT_TASK"
        self.telemetry.start_cycle(
            backend=self.backend_name,
            direction="A_TO_B" if route.source.name == "A" else "B_TO_A",
            task=route.task_name,
            mode="mqtt" if mqtt_cycle else "manual",
            process=workflow["mqtt_flow_process"] if mqtt_cycle else "",
            job_id=workflow["mqtt_flow_job_id"] if mqtt_cycle else "",
            mqtt_timestamps=self.mqtt_workflow.timestamps() if mqtt_cycle else {},
            mqtt_route=self.mqtt_flow_config.to_dict(),
            joint_speed=route.joint_speed_deg_s,
            linear_speed=route.linear_speed_mm_s,
            home=list(HOME_JOINTS_DEG),
            points=points,
            start_joints=self.get_current_joint(),
            master_speed_pct=self._get_master_speed(),
        )

    # ------------------------------------------------------------------
    # Telemetry (read-only)
    # ------------------------------------------------------------------
    def telemetry_directory(self):
        return getattr(self.telemetry, "directory", None)

    def cycle_history(self, limit=50):
        directory = self.telemetry_directory()
        if not directory:
            return []
        flush = getattr(self.telemetry, "flush", None)
        if callable(flush):
            flush(timeout=1.0)
        try:
            return recent_cycles(directory, limit=limit)
        except Exception as exc:
            self._gui_log(f"Telemetry history unavailable: {exc}")
            return []

    def run_phase1_reverse_pick_place(
        self,
        point_a,
        point_b,
        speed,
        point_a_tcp=None,
        point_b_tcp=None,
        point_a_prime=None,
        point_b_prime=None,
        point_a_prime_tcp=None,
        point_b_prime_tcp=None,
        cartesian_speed_mm_s=DEFAULT_PHASE1_CARTESIAN_SPEED_MM_S,
    ):
        """Convenience wrapper for the reverse B -> A cycle."""
        return self.run_phase1_pick_place(
            point_a,
            point_b,
            speed,
            point_a_tcp=point_a_tcp,
            point_b_tcp=point_b_tcp,
            point_a_prime=point_a_prime,
            point_b_prime=point_b_prime,
            point_a_prime_tcp=point_a_prime_tcp,
            point_b_prime_tcp=point_b_prime_tcp,
            cartesian_speed_mm_s=cartesian_speed_mm_s,
            direction="B_TO_A",
        )

    def pick_and_place(self, pointA, pointB, pick, place, speed, repeat=1, loop=False):
        """Compatibility entry point for one deterministic A->B or B->A cycle."""
        pick_key = str(pick).upper()
        place_key = str(place).upper()
        if int(repeat) != 1 or bool(loop):
            self._gui_log("Phase 1 Pick & Place runs one deterministic cycle only")
        if pick_key == "A" and place_key == "B":
            return self.run_phase1_pick_place(pointA, pointB, speed, direction="A_TO_B")
        if pick_key == "B" and place_key == "A":
            return self.run_phase1_pick_place(pointA, pointB, speed, direction="B_TO_A")
        self._gui_log("Phase 1 Pick & Place supports only A->B or B->A")
        return False

    def _task_completed(self, name):
        self._gui_log(f"✓ {name} completed")
        self._gui_completed(name)
        # Manual cycles report on <prefix>/completed; an MQTT process reports
        # only through its configured completion message.
        snapshot = self.mqtt_workflow.snapshot()
        if not (snapshot["mqtt_flow_active"] and snapshot["mqtt_flow_state"] == "ROBOT_TASK"):
            self._mqtt_publish("completed", {"task": name})
        self._mqtt_finish_robot_task(name, success=True, reason="")

    def _task_failed(self, name, reason):
        self._gui_log(f"✗ {name} failed: {reason}")
        self._mqtt_publish("fault", {"task": name, "reason": reason})
        self._mqtt_finish_robot_task(name, success=False, reason=reason)

    # ------------------------------------------------------------------
    # MQTT process orchestration (decisions in application/mqtt_workflow.py)
    # ------------------------------------------------------------------
    def _mqtt_flow_snapshot(self):
        return self.mqtt_workflow.snapshot()

    def _mqtt_publish_topic(self, topic, payload, retain=False, qos=None):
        transport = self.mqtt_transport
        if transport is None or transport.client is None:
            return False
        ok = transport.publish(topic, payload, qos=qos, retain=retain)
        if not ok and transport.last_error:
            self._gui_log(f"MQTT publish failed on {topic}: {transport.last_error}")
        return ok

    def start_mqtt_pick_place_process(
        self,
        process,
        point_a,
        point_b,
        speed,
        point_a_tcp=None,
        point_b_tcp=None,
        point_a_prime=None,
        point_b_prime=None,
        point_a_prime_tcp=None,
        point_b_prime_tcp=None,
        cartesian_speed_mm_s=DEFAULT_PHASE1_CARTESIAN_SPEED_MM_S,
    ):
        """Arm EXPORT (A -> B) or IMPORT (B -> A) and wait for the trigger."""
        process = str(process).strip().lower()
        if process not in {"export", "import"}:
            self._gui_log(f"MQTT process rejected: unsupported process {process!r}")
            return False
        if not self.mqtt_connected:
            self._gui_log("MQTT process rejected: broker is not connected")
            return False
        if not self.app_enabled:
            self._gui_log("MQTT process rejected: APP is disabled")
            return False
        process_state = self._process_snapshot().get("process_state", "IDLE")
        if start_blocked(process_state):
            self._gui_log(
                f"MQTT process rejected: process state is {process_state}; press RESET TASK first"
            )
            return False
        if self._task_thread_active():
            self._gui_log("MQTT process rejected: robot task is already active")
            return False
        source_approach = point_a_prime if process == "export" else point_b_prime
        ok, detail = self.check_start_pose(
            "A_TO_B" if process == "export" else "B_TO_A", source_approach
        )
        if not ok:
            self._gui_log(f"MQTT process rejected: {detail}")
            return False

        route = self.mqtt_flow_config  # snapshot: the armed job keeps this route
        robot_kwargs = {
            "point_a": list(point_a),
            "point_b": list(point_b),
            "speed": float(speed),
            "point_a_tcp": point_a_tcp,
            "point_b_tcp": point_b_tcp,
            "point_a_prime": list(point_a_prime or []),
            "point_b_prime": list(point_b_prime or []),
            "point_a_prime_tcp": point_a_prime_tcp,
            "point_b_prime_tcp": point_b_prime_tcp,
            "cartesian_speed_mm_s": float(cartesian_speed_mm_s),
        }
        ok, detail = self.mqtt_workflow.arm(
            process, route, robot_kwargs, timeout_sec=MQTT_CONVOFF_TIMEOUT_SEC
        )
        if not ok:
            self._gui_log(f"MQTT process rejected: {detail}")
            return False

        self._task_abort.clear()
        self._set_process_state(
            "MQTT_WAIT_CONVOFF",
            f"{process.upper()} armed; waiting {route.trigger_topic}={route.trigger_payload}",
        )
        self._gui_log(
            f"MQTT {process.upper()} workflow armed (job {detail}). "
            f"Waiting for {route.trigger_topic} -> {route.trigger_payload}"
        )
        self._start_mqtt_flow_monitor()
        self._emit_status(force=True)
        return True

    def _start_mqtt_flow_monitor(self):
        if self._mqtt_flow_monitor_thread is not None and self._mqtt_flow_monitor_thread.is_alive():
            return

        def monitor():
            while self.mqtt_workflow.is_active():
                time.sleep(0.2)
                reason = self.mqtt_workflow.expired()
                if reason:
                    self._mqtt_fail_flow(reason)
                    return

        self._mqtt_flow_monitor_thread = threading.Thread(
            target=monitor, name="kr810-mqtt-flow-monitor", daemon=True
        )
        self._mqtt_flow_monitor_thread.start()

    def _mqtt_fail_flow(self, reason):
        process = self.mqtt_workflow.fail(reason)
        if not process:
            return
        self._set_process_state("ERROR", f"MQTT {process.upper()} workflow", str(reason))
        self._gui_log(f"✗ MQTT {process.upper()} workflow failed: {reason}")
        self._emit_status(force=True)

    def _mqtt_handle_master_event(self, raw, retained=False):
        """Handle a message on the configured trigger topic."""
        decision = self.mqtt_workflow.on_trigger(raw, bool(retained), self.mqtt_flow_config)
        if decision.action == "ignore":
            if decision.route is not None:  # trigger payload, but nothing armed / wrong state
                self._gui_log(decision.reason)
            return
        if decision.action == "reject":
            # A retained (stale) trigger must never start motion.
            self._gui_log(f"MQTT {decision.reason}")
            return

        route = decision.route
        if not self.app_enabled:
            self._mqtt_fail_flow(f"APP disabled before {route.trigger_payload}")
            return
        self._set_process_state(
            "MQTT_ROBOT_TASK",
            f"{decision.process.upper()} received {route.trigger_payload}; starting KR810 task",
        )
        self._gui_log(f"MQTT RECEIVED: {route.trigger_topic} -> {route.trigger_payload}")
        started = self.run_phase1_pick_place(**decision.robot_kwargs)
        if not started:
            self._mqtt_fail_flow(f"robot task could not be started after {route.trigger_payload}")

    def _mqtt_finish_robot_task(self, task_name, success, reason=""):
        decision = self.mqtt_workflow.on_task_finished(task_name, success, reason)
        if decision.action == "none":
            return
        process = decision.process
        route = decision.route
        if decision.action == "failed":
            self._gui_log(f"✗ MQTT {process.upper()} robot task failed: {reason}")
            self._emit_status(force=True)
            return

        # Robot physically completed -> publish the configured completion.
        ok = self._mqtt_publish_topic(route.done_topic, route.done_payload, retain=False)
        self.mqtt_workflow.on_done_published(ok)
        self.telemetry.event(
            "mqtt",
            event="done_published" if ok else "done_publish_failed",
            topic=route.done_topic,
            payload=route.done_payload,
            job_id=decision.job_id,
        )
        if ok:
            self._gui_log(
                f"✓ MQTT {process.upper()} complete: {route.done_topic} -> {route.done_payload}"
            )
        else:
            self._set_process_state(
                "ERROR",
                f"{process.upper()} robot completed",
                f"Robot completed but {route.done_payload} publish failed",
            )
            self._gui_log(
                f"✗ Robot completed but MQTT publish failed: {route.done_topic} -> {route.done_payload}"
            )
        self._emit_status(force=True)

    def cancel_mqtt_process(self, reason="operator_abort", update_process_state=True):
        cancelled = self.mqtt_workflow.cancel(reason)
        if cancelled is None:
            return False
        process, previous = cancelled
        # A job that was only waiting for its trigger never started a task
        # thread, so the process state must be closed here explicitly.
        if update_process_state and previous.value == "WAIT_CONVOFF":
            self._set_process_state("ABORTED", f"MQTT {process.upper()} workflow", str(reason))
        self._gui_log(f"MQTT {process.upper()} workflow aborted: {reason}")
        self._emit_status(force=True)
        return True

    # ------------------------------------------------------------------
    # Operator-selectable MQTT route
    # ------------------------------------------------------------------
    def _mqtt_subscriptions(self):
        return (f"{MQTT_PREFIX}/command", self.mqtt_flow_config.trigger_topic)

    def get_mqtt_flow_config(self):
        return self.mqtt_flow_config

    def set_mqtt_flow_config(self, data, persist=True):
        """Validate, persist and apply a new trigger/completion route.

        Returns ``(ok, message)``. Changing the route is refused while an
        EXPORT/IMPORT is armed or a robot task is running, so an in-flight
        process can never switch topics mid-cycle.
        """
        flow_active = self.mqtt_workflow.is_active()
        if flow_active:
            return False, "cannot change the MQTT route while EXPORT/IMPORT is armed"
        if self._task_thread_active():
            return False, "cannot change the MQTT route while a robot task is running"
        try:
            config = validate_flow_config(data)
        except MqttFlowConfigError as exc:
            return False, str(exc)
        if persist:
            try:
                config = self.mqtt_flow_repository.save(config)
            except OSError as exc:
                return False, f"could not save MQTT route: {exc}"
        self.mqtt_flow_config = config
        if self.mqtt_transport is not None:
            if not self.mqtt_transport.set_subscriptions(self._mqtt_subscriptions()):
                self._gui_log(f"MQTT resubscribe failed: {self.mqtt_transport.last_error}")
        self._gui_log(f"MQTT route updated: {config.describe()}")
        self._emit_status(force=True)
        return True, config.describe()

    # ------------------------------------------------------------------
    # MQTT transport
    # ------------------------------------------------------------------
    def _init_mqtt(self):
        transport = self.mqtt_transport
        transport.set_subscriptions(self._mqtt_subscriptions())
        transport.set_callbacks(
            on_connect=self._mqtt_transport_connected,
            on_disconnect=self._mqtt_transport_disconnected,
            on_message=self._mqtt_raw_message,
        )
        if not transport.start():
            self._log_warning(f"MQTT init failed: {transport.last_error}")
        self.mqtt = transport.client

    def _mqtt_transport_connected(self, rc):
        self.mqtt_connected = rc == 0
        if self.mqtt_connected:
            auth_text = f" as {MQTT_USERNAME}" if MQTT_USERNAME else ""
            host = getattr(self.mqtt_transport, "host", MQTT_HOST)
            port = getattr(self.mqtt_transport, "port", MQTT_PORT)
            self._gui_log(
                f"MQTT connected: {host}:{port}{auth_text}; "
                f"subscribed trigger {self.mqtt_flow_config.trigger_topic}"
            )
        else:
            self._gui_log(f"MQTT connect failed, rc={rc}")
        self._emit_status(force=True)

    def _mqtt_transport_disconnected(self, rc):
        self.mqtt_connected = False
        self._emit_status(force=True)

    def _mqtt_on_connect(self, client, userdata, flags, rc):
        """Compatibility wrapper for the previous direct-Paho callback."""
        self._mqtt_transport_connected(rc)

    def _mqtt_on_disconnect(self, client, userdata, rc):
        """Compatibility wrapper for the previous direct-Paho callback."""
        self._mqtt_transport_disconnected(rc)

    def _mqtt_on_message(self, client, userdata, msg):
        """Compatibility wrapper for the previous direct-Paho callback."""
        self._mqtt_raw_message(
            str(msg.topic),
            msg.payload,
            bool(getattr(msg, "retain", False)),
        )

    def _mqtt_raw_message(self, topic, raw_payload, retained=False):
        try:
            raw, payload = parse_payload(raw_payload)

            if topic == self.mqtt_flow_config.trigger_topic:
                self._mqtt_handle_master_event(raw, retained=bool(retained))
                return

            # Manual remote command channel (<prefix>/command).
            if not isinstance(payload, dict):
                payload = {}
            if not payload:
                payload = {"command": raw}
            command = str(payload.get("command", "")).strip().lower()
            if command == "status":
                self._emit_status(force=True)
                return
            if command in {"abort", "abort_task"}:
                self.request_abort()
                return
            if not self.remote_enabled:
                self._mqtt_publish(
                    "fault",
                    {"reason": "remote commands disabled", "command": command},
                )
                return
            self._gui_remote_command(payload)
        except Exception as exc:
            self._mqtt_publish("fault", {"reason": f"mqtt command error: {exc}"})

    def _mqtt_publish(self, suffix, payload, retain=False):
        return self._mqtt_publish_topic(
            f"{MQTT_PREFIX}/{suffix}", payload, retain=retain, qos=MQTT_QOS
        )

    def mqtt_publish_completed(self, message):
        self._mqtt_publish("completed", {"message": str(message)})

    # ------------------------------------------------------------------
    # Shutdown
    # ------------------------------------------------------------------
    def shutdown(self):
        self.request_abort()
        self.stop_jog()
        try:
            # Best effort: reset both trigger outputs.
            self._set_output_blocking(GRIP_OUTPUT_INDEX, 0)
            self._set_output_blocking(RELEASE_OUTPUT_INDEX, 0)
        except Exception:
            pass
        try:
            self.kord.stop()
        except Exception:
            pass
        try:
            if self.mqtt_transport is not None:
                self.mqtt_transport.stop()
                self.mqtt = None
        except Exception:
            pass
        try:
            self.telemetry.close()
        except Exception:
            pass
