#!/usr/bin/env python3

import threading
import time
from typing import Tuple

from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup

from sensor_msgs.msg import JointState
from kr_msgs.msg import JogJoint, SystemState
from kr_msgs.srv import MoveJoint, MoveLinear, SetDiscreteOutput

from .mqtt.protocol import parse_payload
from .mqtt.protocol import build_payload, event_for_process, process_topic
from .mqtt.validation import validate_interlock_message
from .mqtt.transport import MqttTransport
from .mqtt.flow_config import MqttFlowConfigError, validate_flow_config
from .runtime.mqtt_flow_config import MqttFlowConfigRepository
from .robot.gripper import GripperController
from .robot.motion import MotionController
from .tasks.pick_place import PickPlaceTask
from .kord.realtime import KordRealtimeAdapter
from .ros.services import RosMotionServiceAdapter
from .ros.state import (
    RosStateSubscriptionAdapter,
    normalize_joint_positions,
    normalize_system_state,
    ordered_joint_positions,
)

from .config import (
    DEFAULT_PHASE1_CARTESIAN_SPEED_MM_S,
    DEFAULT_MOTION_RATE,
    DIGITAL_OUTPUT_SERVICE,
    GRIP_OUTPUT_INDEX,
    HOME_JOINTS_DEG,
    JOINT_STATE_TOPIC,
    KORD_ROBOT_IP,
    KORD_ROBOT_PORT,
    KORD_SESSION_ID,
    MAX_PHASE1_CARTESIAN_SPEED_MM_S,
    JOG_TOPIC,
    JOINT_UI_UPDATE_HZ,
    MOTION_ARRIVAL_TIMEOUT_SEC,
    MOTION_TOLERANCE_DEG,
    MOVE_JOINT_SERVICE,
    MOVE_LINEAR_SERVICE,
    MQTT_HOST,
    MQTT_PORT,
    MQTT_USERNAME,
    MQTT_PASSWORD,
    MQTT_PREFIX,
    MQTT_QOS,
    RELEASE_OUTPUT_INDEX,
    STATE_STALE_SEC,
    SYSTEM_STATE_TOPIC,
    MQTT_CONVOFF_TIMEOUT_SEC,
    MQTT_EXPORT_TOPIC,
    MQTT_IMPORT_TOPIC,
)


class RosNode(Node):
    """ROS/MQTT backend for the KR810 GUI.

    Important semantics:
    - A successful MoveJoint service response means the command was accepted.
      Completion is reported only after sensed joint positions reach target.
    - ABORT TASK is a software sequence abort. It stops jog publication and
      prevents subsequent task steps, but it is NOT a safety-rated robot stop
      and does not claim to cancel an already accepted MoveJoint.
    - Gripper completion is physical-feedback aware when a checker is supplied;
      otherwise it waits for the digital-output pulse plus a fallback settle
      time and labels that state accordingly.
    """

    def __init__(self):
        super().__init__("kassow_gui")

        self.gui = None
        self.current_joint = [0.0] * 7
        self._state_lock = threading.Lock()
        self._last_state_monotonic = 0.0
        self._last_system_state_monotonic = 0.0
        self._last_joint_state_monotonic = 0.0
        self._last_kord_joint_monotonic = 0.0
        self._last_system_joint = [0.0] * 7
        self._current_tcp_pos = [0.0, 0.0, 0.0]
        self._current_tcp_rot = [0.0, 0.0, 0.0]
        self._joint_source = "/kr/system/state"
        self._master_speed_pct = None
        self._robot_state = "Unknown"
        self._robot_mode = "Unknown"
        self._last_status_emit = 0.0
        self._last_joint_emit = 0.0

        self._motion_lock = threading.Lock()
        self._motion_busy = False
        self._task_abort = threading.Event()
        self._task_thread = None

        # Application process state for one bidirectional pick/place cycle.
        # PickPlaceTask owns the route; MQTT orchestration only consumes its result.
        self._process_lock = threading.Lock()
        self._process_state = "IDLE"
        self._process_step = "Ready"
        self._process_error = ""
        self._process_started_monotonic = 0.0

        self._gripper_lock = threading.Lock()
        self._gripper_busy = False
        self.gripper_feedback_checker = None

        # Software gating only; not robot safety enable/disable.
        self.app_enabled = False
        self.remote_enabled = False

        self.jog_joint_id = None
        self.jog_velocity = 0.0

        self._startup_monotonic = time.monotonic()
        self._external_joint_stream_logged = False
        self.kord = KordRealtimeAdapter(
            robot_ip=KORD_ROBOT_IP,
            robot_port=KORD_ROBOT_PORT,
            session_id=KORD_SESSION_ID,
            on_sample=self._on_kord_sample,
            on_log=self._gui_log,
        )

        # Keep realtime state/joint callbacks independent from long-running
        # motion service traffic.  The older GUI put everything in the node's
        # default mutually-exclusive callback group, which can make UI/model
        # updates appear frozen while a MoveJoint service request is active.
        self._state_group = ReentrantCallbackGroup()
        self._motion_group = ReentrantCallbackGroup()
        self._io_group = ReentrantCallbackGroup()

        self.ros_state = RosStateSubscriptionAdapter(
            self,
            system_state_type=SystemState,
            joint_state_type=JointState,
            system_state_topic=SYSTEM_STATE_TOPIC,
            joint_state_topic=JOINT_STATE_TOPIC,
            system_state_callback=self.state_callback,
            joint_state_callback=self.joint_state_callback,
            callback_group=self._state_group,
            qos=20,
        )
        self.jog_pub = self.create_publisher(JogJoint, JOG_TOPIC, 10)
        self.ros_motion = RosMotionServiceAdapter(
            self,
            move_joint_type=MoveJoint,
            move_linear_type=MoveLinear,
            move_joint_service=MOVE_JOINT_SERVICE,
            move_linear_service=MOVE_LINEAR_SERVICE,
            callback_group=self._motion_group,
        )
        self.move_client = self.ros_motion.move_joint_client
        self.move_linear_client = self.ros_motion.move_linear_client
        self.gripper_client = self.create_client(
            SetDiscreteOutput, DIGITAL_OUTPUT_SERVICE, callback_group=self._io_group
        )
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
            request_factory=SetDiscreteOutput.Request,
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
        self.create_timer(0.01, self.publish_jog, callback_group=self._state_group)
        self.create_timer(1.0, self._ensure_realtime_joint_bridge, callback_group=self._state_group)

        # MQTT orchestration context. The network thread only advances a small
        # event state machine; robot motion remains on the task worker.
        self._mqtt_flow_lock = threading.Lock()
        self._mqtt_flow = None
        self._mqtt_flow_monitor_thread = None

        # Operator-selectable trigger/completion route (default MASTER=CONVOFF
        # -> robot -> MASTER=CONVON). Loaded from runtime data, never source.
        self.mqtt_flow_repository = MqttFlowConfigRepository()
        self.mqtt_flow_config = self.mqtt_flow_repository.load()
        self._mqtt_flow_config_notice = self.mqtt_flow_repository.last_error

        self.mqtt_connected = False
        self.mqtt_transport = None
        self.mqtt = None  # Compatibility alias for callers that inspect the Paho client.
        self._init_mqtt()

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
        if self.gui is not None:
            self.gui.log_signal.emit(str(text))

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

    def _native_kord_paths(self):
        return self.kord.native_paths()

    def _build_direct_kord_reader(self):
        return self.kord.build_reader()

    def _start_direct_kord_reader(self):
        return self.kord.start_reader()

    def _verify_direct_kord_reader(self, proc):
        return self.kord.verify_reader(proc)

    def _read_kord_joint_stdout(self, proc):
        return self.kord.read_stdout(proc)

    def _read_kord_joint_stderr(self, proc):
        return self.kord.read_stderr(proc)

    def _start_ros_joint_bridge_fallback(self):
        return self.kord.start_ros_fallback()

    def _on_kord_sample(self, joints, master_speed_pct, received_at):
        with self._state_lock:
            self.current_joint = list(joints)
            self._last_kord_joint_monotonic = float(received_at)
            self._last_state_monotonic = float(received_at)
            self._joint_source = "KORD direct"
            if master_speed_pct is not None:
                self._master_speed_pct = float(master_speed_pct)
        self._emit_joint_ui_if_due()
        self._emit_status()

    # ------------------------------------------------------------------
    # Status / state
    # ------------------------------------------------------------------
    @property
    def motion_busy(self):
        return self._motion_busy

    @property
    def gripper_busy(self):
        return self._gripper_busy

    def _set_process_state(self, state, step="", error=""):
        state = str(state).strip().upper() or "IDLE"
        with self._process_lock:
            changed = (
                state != self._process_state
                or str(step) != self._process_step
                or str(error) != self._process_error
            )
            self._process_state = state
            self._process_step = str(step)
            self._process_error = str(error)
            if state in {"STARTING", "MOVE_A", "GRIP", "TRANSIT_HOME", "MOVE_B", "RELEASE", "FINAL_HOME"}:
                if self._process_started_monotonic <= 0.0:
                    self._process_started_monotonic = time.monotonic()
            elif state in {"IDLE", "DONE", "ERROR", "ABORTED"}:
                if state == "IDLE":
                    self._process_started_monotonic = 0.0
        if changed:
            self._emit_status(force=True)

    def _process_snapshot(self):
        with self._process_lock:
            elapsed = (
                time.monotonic() - self._process_started_monotonic
                if self._process_started_monotonic > 0.0
                else 0.0
            )
            return {
                "process_state": self._process_state,
                "process_step": self._process_step,
                "process_error": self._process_error,
                "process_elapsed_sec": elapsed,
            }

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
        now = time.monotonic()
        normalized = normalize_system_state(msg)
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
        return (
            self._last_system_state_monotonic > 0.0
            and time.monotonic() - self._last_system_state_monotonic <= STATE_STALE_SEC
        )

    def _joint_state_is_fresh(self):
        return (
            self._last_state_monotonic > 0.0
            and time.monotonic() - self._last_state_monotonic <= STATE_STALE_SEC
        )

    def get_current_tcp_pose(self):
        with self._state_lock:
            if not self._state_is_fresh():
                return None
            return {
                "pos": list(self._current_tcp_pos),
                "rot": list(self._current_tcp_rot),
            }

    def _status_dict(self):
        process = self._process_snapshot()
        return {
            "robot_connected": self._state_is_fresh() or self._joint_state_is_fresh(),
            "ros": "Running",
            "robot_state": self._robot_state,
            "robot_mode": self._robot_mode,
            "motion_busy": self._motion_busy,
            "gripper_busy": self._gripper_busy,
            "app_enabled": self.app_enabled,
            "remote_enabled": self.remote_enabled,
            "mqtt_connected": self.mqtt_connected,
            **self._mqtt_flow_snapshot(),
            "mqtt_route": self.mqtt_flow_config.to_dict(),
            "joint_source": self._joint_source,
            "system_state_age": (time.monotonic() - self._last_system_state_monotonic) if self._last_system_state_monotonic else None,
            "joint_feedback_age": (time.monotonic() - self._last_state_monotonic) if self._last_state_monotonic else None,
            "tcp_pos": list(self._current_tcp_pos),
            "tcp_rot": list(self._current_tcp_rot),
            "master_speed_pct": self._master_speed_pct,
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
        if self._task_thread is not None and self._task_thread.is_alive():
            self._gui_log("Cannot reset while a task thread is still active")
            return False
        self._task_abort.clear()
        self._set_process_state("IDLE", "Ready")
        self._gui_log("Task state reset -> IDLE")
        return True

    def request_abort(self):
        self._task_abort.set()
        self.cancel_mqtt_process("operator_abort")
        self.stop_jog()
        if self._task_thread is not None and self._task_thread.is_alive():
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
        if self.jog_joint_id is None:
            return
        msg = JogJoint()
        msg.jsvel = [0.0] * 7
        msg.jsvel[self.jog_joint_id] = float(self.jog_velocity)
        self.jog_pub.publish(msg)

    def jog_joint(self, joint, velocity):
        if not self.app_enabled:
            self._gui_log("Jog rejected: APP is disabled")
            return
        if self._motion_busy:
            self._gui_log("Jog rejected: robot motion command is active")
            return
        if not 0 <= int(joint) < 7:
            return
        self.jog_joint_id = int(joint)
        self.jog_velocity = float(velocity)
        self._gui_log(f"Jog J{joint + 1}: {velocity}")

    def stop_jog(self):
        self.jog_joint_id = None
        self.jog_velocity = 0.0
        try:
            msg = JogJoint()
            msg.jsvel = [0.0] * 7
            self.jog_pub.publish(msg)
        except Exception:
            pass

    # ------------------------------------------------------------------
    # Cartesian XYZ step using MoveLinear
    # ------------------------------------------------------------------
    def _wait_linear_target(self, target_pos, timeout_sec):
        return self.motion_controller.wait_for_linear_arrival(target_pos, timeout_sec)

    def _execute_linear_delta(self, dx_mm, dy_mm, dz_mm, speed_mm_s):
        return self.motion_controller.move_linear_delta(
            dx_mm, dy_mm, dz_mm, speed_mm_s
        )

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
        if self._task_thread is not None and self._task_thread.is_alive():
            self._gui_log(f"{name} rejected: another task is running")
            return False
        if not self.app_enabled:
            self._gui_log(f"{name} rejected: APP is disabled")
            return False
        self._task_abort.clear()
        self._task_thread = threading.Thread(
            target=worker, daemon=True, name=f"task-{name}"
        )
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
            min(
                float(MAX_PHASE1_CARTESIAN_SPEED_MM_S),
                float(cartesian_speed_mm_s),
            ),
        )

        def on_event(event):
            if event.kind == "step_changed":
                self._set_process_state(event.step, event.message)
            elif event.kind == "action_completed":
                self._gui_log(event.message)

        task = PickPlaceTask(
            self.motion_controller,
            self.gripper_controller,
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
        if process_state in {"ERROR", "ABORTED", "ABORT_REQUESTED"}:
            self._gui_log(
                f"Phase 1 rejected: process state is {process_state}; press RESET TASK first"
            )
            return False

        source_name = route.source.name
        destination_name = route.destination.name
        source_approach_name = route.source_approach.name
        destination_approach_name = route.destination_approach.name

        def worker():
            self._set_process_state(
                "STARTING",
                f"{route.direction_text} preflight: state + KORD + MoveJoint + MoveLinear + gripper",
            )
            if not self._state_is_fresh():
                result_step = "PREFLIGHT_STATE"
                result_reason = "Kassow /kr/system/state is unavailable/stale before start"
            elif not self.wait_for_kord_feedback(timeout_sec=6.0):
                result_step = "PREFLIGHT_KORD"
                detail = self.kord.last_error or "no direct KORD heartbeat"
                result_reason = f"direct KORD feedback unavailable: {detail}"
            elif not self.move_client.wait_for_service(timeout_sec=2.0):
                result_step = "PREFLIGHT_MOVEJOINT"
                result_reason = "MoveJoint service unavailable"
            elif not self.move_linear_client.wait_for_service(timeout_sec=2.0):
                result_step = "PREFLIGHT_MOVELINEAR"
                result_reason = "MoveLinear service unavailable"
            elif not self.gripper_client.wait_for_service(timeout_sec=2.0):
                result_step = "PREFLIGHT_GRIPPER"
                result_reason = "gripper service unavailable"
            else:
                result_step = result_reason = None

            if result_step is not None:
                if self._task_abort.is_set():
                    self._set_process_state("ABORTED", result_step, result_reason)
                    self._gui_log(
                        f"{route.task_name} aborted during {result_step}: {result_reason}"
                    )
                else:
                    self._set_process_state("ERROR", result_step, result_reason)
                    self._task_failed(
                        route.task_name, f"{result_step}: {result_reason}"
                    )
                return

            self._gui_log(
                f"PHASE 1 v7 START — {route.direction_text} HYBRID MOTION: "
                f"1 MoveJoint current->{source_approach_name} | "
                f"2 MoveLinear {source_approach_name}->{source_name}->GRIP->{source_approach_name} | "
                f"3 MoveJoint {source_approach_name}->{destination_approach_name} | "
                f"4 MoveLinear {destination_approach_name}->{destination_name}->RELEASE->{destination_approach_name} | "
                f"5 MoveJoint {destination_approach_name}->HOME. "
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
                self._gui_log(
                    f"{route.task_name} aborted during {result.step}: {result.reason}"
                )
            else:
                self._set_process_state("ERROR", result.step, result.reason)
                self._task_failed(
                    route.task_name, f"{result.step}: {result.reason}"
                )

        return self._start_task_thread(worker, route.task_name)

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

        with self._mqtt_flow_lock:
            mqtt_process_active = (
                isinstance(self._mqtt_flow, dict)
                and self._mqtt_flow.get("active")
                and self._mqtt_flow.get("state")
                == "ROBOT_TASK"
            )

        # Task thủ công vẫn có completed.
        # EXPORT/IMPORT MQTT chỉ gửi CONVON.
        if not mqtt_process_active:
            self._mqtt_publish(
                "completed",
                {"task": name},
            )

        self._mqtt_finish_robot_task(
            name,
            success=True,
            reason="",
        )

    def _task_failed(self, name, reason):
        self._gui_log(f"✗ {name} failed: {reason}")
        self._mqtt_publish("fault", {"task": name, "reason": reason})
        self._mqtt_finish_robot_task(name, success=False, reason=reason)

    # ------------------------------------------------------------------
    # MQTT process orchestration
    # ------------------------------------------------------------------
    def _mqtt_flow_snapshot(self):
        with self._mqtt_flow_lock:
            flow = dict(self._mqtt_flow) if isinstance(self._mqtt_flow, dict) else None
        if not flow:
            return {
                "mqtt_flow_active": False,
                "mqtt_flow_process": "",
                "mqtt_flow_state": "IDLE",
                "mqtt_flow_job_id": "",
                "mqtt_flow_last_event": "",
            }
        return {
            "mqtt_flow_active": bool(flow.get("active")),
            "mqtt_flow_process": str(flow.get("process", "")),
            "mqtt_flow_state": str(flow.get("state", "IDLE")),
            "mqtt_flow_job_id": str(flow.get("job_id", "")),
            "mqtt_flow_last_event": str(flow.get("last_event", "")),
        }

    def _mqtt_publish_topic(self, topic, payload, retain=False, qos=None):
        if self.mqtt_transport is None or self.mqtt_transport.client is None:
            return False
        ok = self.mqtt_transport.publish(topic, payload, qos=qos, retain=retain)
        if not ok and self.mqtt_transport.last_error:
            self._gui_log(f"MQTT publish failed on {topic}: {self.mqtt_transport.last_error}")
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
        """Arm EXPORT/IMPORT and wait for MASTER=CONVOFF.

        EXPORT:
            wait CONVOFF -> A_TO_B -> publish CONVON

        IMPORT:
            wait CONVOFF -> B_TO_A -> publish CONVON
        """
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
        if process_state in {"ERROR", "ABORTED", "ABORT_REQUESTED"}:
            self._gui_log(
                f"MQTT process rejected: process state is {process_state}; "
                "press RESET TASK first"
            )
            return False

        if self._task_thread is not None and self._task_thread.is_alive():
            self._gui_log("MQTT process rejected: robot task is already active")
            return False

        with self._mqtt_flow_lock:
            if isinstance(self._mqtt_flow, dict) and self._mqtt_flow.get("active"):
                self._gui_log(
                    f"MQTT process rejected: {self._mqtt_flow.get('process')} "
                    f"job {self._mqtt_flow.get('job_id')} is already active"
                )
                return False
            route = self.mqtt_flow_config
            prefix = "EXP" if process == "export" else "IMP"
            job_id = f"{prefix}_{time.strftime('%Y%m%d_%H%M%S')}"

            task_name = (
                "Phase 1 Forward A -> B"
                if process == "export"
                else "Phase 1 Reverse B -> A"
            )

            self._mqtt_flow = {
                "active": True,
                "process": process,
                "job_id": job_id,
                "seen_interlocks": set(),

                "state": "WAIT_CONVOFF",
                "last_event": "",
                "route": route,

                "task_name": task_name,

                "deadline": time.monotonic() + MQTT_CONVOFF_TIMEOUT_SEC,

                "robot_kwargs": {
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

                    "direction": (
                        "A_TO_B"
                        if process == "export"
                        else "B_TO_A"
                    ),
                },
            }

        self._task_abort.clear()

        self._set_process_state(
            "MQTT_WAIT_CONVOFF",
            f"{process.upper()} armed; waiting "
            f"{route.trigger_topic}={route.trigger_payload}",
        )

        self._gui_log(
            f"MQTT {process.upper()} workflow armed. "
            f"Waiting for {route.trigger_topic} -> {route.trigger_payload}"
        )

        self._start_mqtt_flow_monitor()
        self._emit_status(force=True)

        return True

    def _start_mqtt_flow_monitor(self):
        if self._mqtt_flow_monitor_thread is not None and self._mqtt_flow_monitor_thread.is_alive():
            return

        def monitor():
            while True:
                time.sleep(0.2)
                with self._mqtt_flow_lock:
                    flow = dict(self._mqtt_flow) if isinstance(self._mqtt_flow, dict) else None
                if not flow or not flow.get("active"):
                    return
                deadline = flow.get("deadline")
                if deadline is None:
                    continue
                if time.monotonic() <= float(deadline):
                    continue
                state = str(flow.get("state", "UNKNOWN"))
                route = flow.get("route") or self.mqtt_flow_config
                expected = {
                    "WAIT_CONVOFF": f"{route.trigger_topic}={route.trigger_payload}",
                }.get(state, state)
                self._mqtt_fail_flow(f"timeout waiting for {expected}")
                return

        self._mqtt_flow_monitor_thread = threading.Thread(
            target=monitor, name="kr810-mqtt-flow-monitor", daemon=True
        )
        self._mqtt_flow_monitor_thread.start()

    def _mqtt_fail_flow(self, reason):
        with self._mqtt_flow_lock:
            if (
                not isinstance(self._mqtt_flow, dict)
                or not self._mqtt_flow.get("active")
            ):
                return

            flow = dict(self._mqtt_flow)

            self._mqtt_flow["active"] = False
            self._mqtt_flow["state"] = "ERROR"
            self._mqtt_flow["deadline"] = None
            self._mqtt_flow["last_event"] = str(reason)

        process = str(
            flow.get("process", "process")
        )

        self._set_process_state(
            "ERROR",
            f"MQTT {process.upper()} workflow",
            str(reason),
        )

        self._gui_log(
            f"✗ MQTT {process.upper()} "
            f"workflow failed: {reason}"
        )

        self._emit_status(force=True)

    def _mqtt_handle_master_event(self, raw, retained=False):
        route = self.mqtt_flow_config

        # Only the configured trigger payload can start the robot. Any other
        # payload on the trigger topic (including our own completion echo when
        # both routes share a topic) is ignored.
        if not route.trigger_matches(raw):
            return

        # A retained (stale) trigger must never start motion.
        if retained:
            self._gui_log(
                f"MQTT {route.trigger_topic}={route.trigger_payload} rejected: retained message"
            )
            return

        with self._mqtt_flow_lock:
            if (
                not isinstance(self._mqtt_flow, dict)
                or not self._mqtt_flow.get("active")
            ):
                self._gui_log(
                    f"{route.trigger_payload} ignored: no EXPORT/IMPORT is armed"
                )
                return

            if self._mqtt_flow.get("state") != "WAIT_CONVOFF":
                self._gui_log(
                    f"{route.trigger_payload} ignored: "
                    f"state={self._mqtt_flow.get('state')}"
                )
                return

            process = str(
                self._mqtt_flow.get("process", "")
            )

            route = self._mqtt_flow.get("route") or route
            self._mqtt_flow["state"] = "ROBOT_TASK"
            self._mqtt_flow["last_event"] = route.trigger_payload
            self._mqtt_flow["deadline"] = None

            kwargs = dict(
                self._mqtt_flow.get("robot_kwargs", {})
            )

        if not self.app_enabled:
            self._mqtt_fail_flow(
                f"APP disabled before {route.trigger_payload}"
            )
            return

        self._set_process_state(
            "MQTT_ROBOT_TASK",
            f"{process.upper()} received {route.trigger_payload}; "
            "starting KR810 task",
        )

        self._gui_log(
            f"MQTT RECEIVED: "
            f"{route.trigger_topic} -> "
            f"{route.trigger_payload}"
        )

        started = self.run_phase1_pick_place(**kwargs)

        if not started:
            self._mqtt_fail_flow(
                f"robot task could not be started after {route.trigger_payload}"
            )

    def _mqtt_handle_process_event(self, topic, raw_payload, retained=False):
        if isinstance(raw_payload, dict):
            payload = raw_payload
            raw = str(payload.get("event", ""))
        else:
            raw, payload = parse_payload(raw_payload)

        with self._mqtt_flow_lock:
            flow = self._mqtt_flow if isinstance(self._mqtt_flow, dict) else None

            if flow is None or not flow.get("active"):
                return

            validation = validate_interlock_message(
                topic,
                payload,
                flow,
                retained=bool(retained),
                now=time.time(),
            )
            if not validation.accepted:
                self._gui_log(
                    f"MQTT interlock rejected on {topic}: {validation.reason}"
                )
                return

            seen_interlocks = flow.setdefault("seen_interlocks", set())
            seen_interlocks.add(validation.fingerprint)

        self._gui_log(
            f"MQTT interlock accepted on {topic}: {validation.event}"
        )

        # Preserve the current MASTER/CONVOFF-driven workflow; process-topic
        # validation is used to gate interlock consumers and deduplicate input.
        if raw and topic == self.mqtt_flow_config.trigger_topic:
            self._mqtt_handle_master_event(raw, retained=retained)

    def _mqtt_emit_process_event(self, process, kind, job_id, *, extra=None):
        payload = build_payload(
            event_for_process(process, kind),
            process,
            job_id,
            extra=extra,
        )
        return self._mqtt_publish_topic(
            process_topic(process),
            payload,
            retain=False,
            qos=MQTT_QOS,
        )

    def _mqtt_finish_robot_task(
        self,
        task_name,
        success,
        reason="",
    ):
        with self._mqtt_flow_lock:
            if (
                not isinstance(self._mqtt_flow, dict)
                or not self._mqtt_flow.get("active")
            ):
                return

            if self._mqtt_flow.get("state") != "ROBOT_TASK":
                return

            if (
                str(task_name)
                != str(self._mqtt_flow.get("task_name"))
            ):
                return

            flow = dict(self._mqtt_flow)

        process = str(flow.get("process"))
        route = flow.get("route") or self.mqtt_flow_config

        # Robot task failed
        if not success:
            with self._mqtt_flow_lock:
                self._mqtt_flow["active"] = False
                self._mqtt_flow["state"] = "ERROR"
                self._mqtt_flow["deadline"] = None
                self._mqtt_flow["last_event"] = str(reason)

            self._gui_log(
                f"✗ MQTT {process.upper()} "
                f"robot task failed: {reason}"
            )

            self._emit_status(force=True)
            return

        # Robot physically completed -> publish the configured completion.
        ok = self._mqtt_publish_topic(
            route.done_topic,
            route.done_payload,
            retain=False,
        )

        if ok:
            with self._mqtt_flow_lock:
                self._mqtt_flow["active"] = False
                self._mqtt_flow["state"] = "DONE"
                self._mqtt_flow["deadline"] = None
                self._mqtt_flow["last_event"] = route.done_payload

            self._gui_log(
                f"✓ MQTT {process.upper()} complete: "
                f"{route.done_topic} -> "
                f"{route.done_payload}"
            )

        else:
            with self._mqtt_flow_lock:
                self._mqtt_flow["active"] = False
                self._mqtt_flow["state"] = "ERROR"
                self._mqtt_flow["deadline"] = None
                self._mqtt_flow["last_event"] = "CONVON_PUBLISH_FAILED"

            self._set_process_state(
                "ERROR",
                f"{process.upper()} robot completed",
                f"Robot completed but {route.done_payload} publish failed",
            )

            self._gui_log(
                f"✗ Robot completed but MQTT publish failed: "
                f"{route.done_topic} -> "
                f"{route.done_payload}"
            )

        self._emit_status(force=True)

    def cancel_mqtt_process(self, reason="operator_abort"):
        with self._mqtt_flow_lock:
            if (
                not isinstance(self._mqtt_flow, dict)
                or not self._mqtt_flow.get("active")
            ):
                return False

            flow = dict(self._mqtt_flow)

            self._mqtt_flow["active"] = False
            self._mqtt_flow["state"] = "ABORTED"
            self._mqtt_flow["deadline"] = None
            self._mqtt_flow["last_event"] = str(reason)

        process = str(
            flow.get("process", "")
        )

        self._gui_log(
            f"MQTT {process.upper()} workflow aborted: "
            f"{reason}"
        )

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
        with self._mqtt_flow_lock:
            flow_active = isinstance(self._mqtt_flow, dict) and bool(
                self._mqtt_flow.get("active")
            )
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
                self._gui_log(
                    f"MQTT resubscribe failed: {self.mqtt_transport.last_error}"
                )
        self._gui_log(f"MQTT route updated: {config.describe()}")
        self._emit_status(force=True)
        return True, config.describe()

    # ------------------------------------------------------------------
    # MQTT
    # ------------------------------------------------------------------
    def _init_mqtt(self):
        self.mqtt_transport = MqttTransport(
            host=MQTT_HOST,
            port=MQTT_PORT,
            username=MQTT_USERNAME,
            password=MQTT_PASSWORD,
            qos=MQTT_QOS,
            subscriptions=self._mqtt_subscriptions(),
        )
        self.mqtt_transport.set_callbacks(
            on_connect=self._mqtt_transport_connected,
            on_disconnect=self._mqtt_transport_disconnected,
            on_message=self._mqtt_raw_message,
        )
        if not self.mqtt_transport.start():
            self.get_logger().warning(
                f"MQTT init failed: {self.mqtt_transport.last_error}"
            )
        self.mqtt = self.mqtt_transport.client

    def _mqtt_transport_connected(self, rc):
        self.mqtt_connected = rc == 0
        if self.mqtt_connected:
            auth_text = f" as {MQTT_USERNAME}" if MQTT_USERNAME else ""
            self._gui_log(
                f"MQTT connected: "
                f"{MQTT_HOST}:{MQTT_PORT}{auth_text}; "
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

            if topic in {MQTT_EXPORT_TOPIC, MQTT_IMPORT_TOPIC}:
                self._mqtt_handle_process_event(
                    topic,
                    raw_payload,
                    retained=bool(retained),
                )
                return

            if topic == self.mqtt_flow_config.trigger_topic:
                self._mqtt_handle_master_event(
                    raw,
                    retained=bool(retained),
                )
                return

            # Legacy/manual remote command channel remains separate from the
            # automatic EXPORT/IMPORT interlock topics.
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
