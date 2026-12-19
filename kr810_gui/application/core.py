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

import json
import math
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Tuple

import numpy as np

from ..camera_pick.calibration import CalibrationError, load_calibration
from ..camera_pick.overlay import overlay_points
from ..camera_pick.speeds import load_speeds, save_speeds, validate_speeds
from ..mqtt.broker_config import MqttBrokerConfigError
from ..mqtt.flow_config import (
    MqttFlowConfigError,
    _validate_payload,
    _validate_topic,
    normalize_payload,
    validate_flow_config,
)
from ..mqtt.protocol import parse_payload
from ..robot.gripper import GripperController
from ..robot.motion import MotionController
from ..ros.state import normalize_joint_positions, normalize_system_state, ordered_joint_positions
from ..kinematics import load_kr810_chain
from ..kinematics.motion_checks import (
    check_linear_path,
    check_linear_step,
    model_position_error_mm,
    plan_joint_step,
    singularity_speed_scale,
)
from ..runtime.mqtt_broker_config import MqttBrokerRepository
from ..runtime.mqtt_flow_config import MqttFlowConfigRepository
from ..settings.gripper import GRIP_OUTPUT_INDEX, RELEASE_OUTPUT_INDEX
from ..settings.motion import (
    DEFAULT_MOTION_RATE,
    DEFAULT_PHASE1_CARTESIAN_SPEED_MM_S,
    HOME_JOINTS_DEG,
    JOG_DEADMAN_SEC,
    JOG_FRAME_SELECT_TIMEOUT_SEC,
    JOINT_STEP_ARRIVAL_CHECK_MM,
    JOINT_STEP_LIMIT_MARGIN_DEG,
    JOINT_STEP_MAX_DEVIATION_MM,
    JOINT_STEP_MAX_JOINT_CHANGE_DEG,
    JOINT_STEP_MAX_ROTATION_DEVIATION_DEG,
    JOINT_STEP_MAX_SPEED_DEG_S,
    JOINT_STEP_MODEL_TOLERANCE_MM,
    KORD_ARRIVAL_MAX_AGE_SEC,
    MAX_LINEAR_JOG_SPEED_MM_S,
    MAX_PHASE1_CARTESIAN_SPEED_MM_S,
    MOTION_ARRIVAL_TIMEOUT_SEC,
    MOTION_TOLERANCE_DEG,
    GO_TO_PATH_SAMPLES,
    GO_TO_START_TOL_DEG,
    GO_TO_START_TOL_MM,
    PHASE1_LINEAR_NO_PROGRESS_TIMEOUT_SEC,
    START_POSE_TOLERANCE_DEG,
    STATE_STALE_SEC,
    TOOL_OFFSET_MM,
    XYZ_HOLD_POSITION_MM,
    XYZ_HOLD_ROTATION_DEG,
    XYZ_NEAR_SINGULAR_SPEED_MM_S,
    XYZ_POSE_MAX_AGE_SEC,
    XYZ_SETTLE_TIMEOUT_SEC,
)
from ..settings.mqtt import (
    MQTT_CONVOFF_TIMEOUT_SEC,
    MQTT_HOST,
    MQTT_PORT,
    MQTT_PREFIX,
    MQTT_QOS,
    MQTT_USERNAME,
)
from ..settings.process import DROP_CLEARANCE_DEFAULT_MM, PROCESS_DATA_DIR
from ..settings.ros import JOGGING_FRAME_BASE, SYSTEM_STATE_TOPIC
from ..settings.runtime import TELEMETRY_DIR, TELEMETRY_ENABLED, TELEMETRY_SAMPLE_HZ
from ..settings.ui import JOINT_UI_UPDATE_HZ
from ..settings.camera_pick import (
    CAMERA_PICK_CALIBRATION_PATH,
    CAMERA_PICK_ENABLED,
    CAMERA_PICK_MOLD_CALIBRATION_PATH,
    CAMERA_PICK_SPEEDS_PATH,
    POSE_TOL_DEG as CAMERA_PICK_POSE_TOL_DEG,
    POSE_TOL_MM as CAMERA_PICK_POSE_TOL_MM,
    VISION_CODE_DIR,
    VISION_WORKER_PYTHON,
    WORKER_HELLO_TIMEOUT_SEC,
    WORKER_MEASURE_TIMEOUT_SEC,
)
from ..robot.go_to import check_joint_target, check_xyz_target, plan_legs
from ..tasks.pick_place import PickPlaceTask, check_start_pose
from ..telemetry import CycleRecorder, NullRecorder, RecordingGripper, RecordingMotion
from ..telemetry.analysis import recent_cycles
from .calibration_check import CalibrationCheck
from .camera_pick_combined import CombinedWizard
from .camera_pick_wizard import CameraPickWizard
from .mqtt_workflow import FlowState, MqttWorkflow
from .process_control import ProcessControl, make_camera_task
from .process_state import ProcessPhase, ProcessStateTracker, phase_of, start_blocked
from ..vision.worker_client import VisionWorkerClient, WorkerError
from .status_publisher import StatusPublishPolicy

CAMERA_PICK_WORKER_SCRIPT = Path(__file__).resolve().parents[1] / "vision" / "worker" / "camera_pick_worker.py"

# Bounded retries of a failed zero JogJoint publish (about 0.5 s at the 10 ms
# jog timer). The pending-stop latch stays set after that until a zero is
# actually published, so a new jog stays blocked (fail closed).
_JOG_ZERO_RETRY_TICKS = 50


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
        mqtt_broker_repository=None,
        telemetry=None,
        jog_frame_client=None,
        jog_frame_request_factory=None,
        camera_pick_enabled=None,
        camera_pick_calibration_path=None,
        camera_pick_measure=None,
        camera_pick_worker_factory=None,
        camera_pick_speeds_path=None,
        process_dir=None,
    ):
        self.gui = None
        # Camera-centred pick (phase 1, spec 2026-12-08): off unless enabled.
        self.camera_pick_enabled = CAMERA_PICK_ENABLED if camera_pick_enabled is None else bool(camera_pick_enabled)
        self.camera_pick_calibration_path = Path(camera_pick_calibration_path or CAMERA_PICK_CALIBRATION_PATH)
        self.camera_mold_calibration_path = (
            Path(camera_pick_calibration_path).with_name("camera_pick_mold.json") if camera_pick_calibration_path
            else CAMERA_PICK_MOLD_CALIBRATION_PATH)
        # Operator run speeds (spec 2026-12-09-camera-pick-speeds). A custom calibration path (tests, offline)
        # keeps its speeds file next to it, so nothing writes to the operator's ~/.config by accident.
        if camera_pick_speeds_path is None:
            camera_pick_speeds_path = (Path(camera_pick_calibration_path).parent / "camera_pick_speeds.json"
                                       if camera_pick_calibration_path else CAMERA_PICK_SPEEDS_PATH)
        self.camera_pick_speeds_path = Path(camera_pick_speeds_path)
        self._camera_pick_speeds, self._camera_pick_speed_notices = load_speeds(self.camera_pick_speeds_path)
        self.camera_pick_measure = camera_pick_measure  # injected camera (offline/tests); None = vision worker
        self._camera_pick_worker_factory = camera_pick_worker_factory or self._default_camera_pick_worker
        self._camera_pick_client = None
        self._camera_pick_worker_state = ("not started", "")
        self.camera_pick_state = {"state": "idle", "step": "", "reason": "", "last": None}
        self.camera_pick_wizard = CameraPickWizard(self)
        self.camera_mold_wizard = CameraPickWizard(self, target="mold")
        self.camera_combined_wizard = CombinedWizard(self)
        self.calibration_check = CalibrationCheck(self)
        self.camera_pick_compare = None   # injected photo comparison (tests); None = vision worker
        self._calibration_history = {"disc": {"rows": [], "state": ""}, "mold": {"rows": [], "state": ""}}
        self._camera_pick_verified_cache = {}  # target -> (file mtime, verified)
        # Operator-built processes (spec 2026-12-11): lists, tray, warehouse commands, cell memory.
        self.processes = ProcessControl(self, process_dir or PROCESS_DATA_DIR)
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
        # Replaced (never mutated) by every ABORT and RESET. A task start
        # remembers the generation it was accepted in and is refused if it
        # changed before the task thread exists; see _start_task_thread.
        self._abort_epoch = object()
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
        # S5 Cartesian jog (Kassow jog_linear, BASE frame). Same lock, dead-man,
        # zero latch and arbitration as the joint jog. No velocity is published
        # before SelectJoggingFrame(BASE) for *this* jog answered success.
        self.jog_frame_client = jog_frame_client
        self.jog_frame_request_factory = jog_frame_request_factory
        self.jog_linear_axis = None  # 0/1/2 = BASE X/Y/Z while a Cartesian jog is held
        self.jog_linear_velocity = 0.0  # mm/s, signed
        self._jog_linear_scale = 1.0  # singularity slow-down (MoveIt Servo band)
        self._jog_frame_future = None
        self._jog_frame_ready = False
        self._jog_frame_deadline = 0.0
        self._jog_session = None
        self._linear_jog_used = False  # from then on every zero also covers JogLinear
        # Guards all jog state and every JogJoint publication. Leaf lock: no
        # logging, status, MQTT, abort or other lock while it is held.
        self._jog_lock = threading.Lock()
        self._jog_stop_pending = False
        self._jog_zero_retries_left = 0
        # Robot command arbitration: at most one owner among a sequence task,
        # a manual command and an active jog (the jog state itself is the jog
        # owner). Lock order: _command_lock -> _jog_lock. Leaf otherwise: no
        # logging, status, MQTT, abort or thread start while it is held.
        self._command_lock = threading.Lock()
        self._command_owner = None  # (kind, name, unique) while a task/manual command owns the robot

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
        # XYZ step (S3/S4). The kinematics model is loaded lazily, once; it only
        # refuses or slows an XYZ request, it never creates one.
        self._kinematics = None
        self._kinematics_error = None
        self._xyz_hold = None  # (position, orientation) last commanded by an XYZ step
        # Manual "Đi tới" (spec 2026-12-11): outcome of the last request, for the GUI.
        self._go_to_state = {"seq": 0, "kind": "", "state": "idle", "reason": ""}
        self.tool_offset_mm = TOOL_OFFSET_MM  # from a passing S2 validation, or None
        self._joint_step_disabled_reason = ""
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
        # Operator-selected broker address (runtime data); overrides KR810_MQTT_HOST/PORT.
        self.mqtt_broker_repository = mqtt_broker_repository or MqttBrokerRepository()
        self.processes.load_warehouse()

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
        for notice in self._camera_pick_speed_notices:
            self._gui_log(f"Camera pick: {notice}")
        self._camera_pick_speed_notices = []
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
            # Kind of the current robot-command owner ("task"/"manual") or None
            # (plain attribute read: the UI only greys out buttons with it).
            "command_owner": (self._command_owner or (None,))[0],
            "app_enabled": self.app_enabled,
            "remote_enabled": self.remote_enabled,
            "mqtt_connected": self.mqtt_connected,
            "mqtt_host": str(getattr(self.mqtt_transport, "host", "")),
            "mqtt_port": int(getattr(self.mqtt_transport, "port", 0) or 0),
            **self._mqtt_flow_snapshot(),
            "mqtt_route": self.mqtt_flow_config.to_dict(),
            "joint_source": joint_source,
            "system_state_age": (now - last_system) if last_system else None,
            "joint_feedback_age": (now - last_joint) if last_joint else None,
            "tcp_pos": tcp_pos,
            "tcp_rot": tcp_rot,
            "master_speed_pct": master_speed,
            "kord_live": self.kord_feedback_live(),
            "camera_pick_state": self.camera_pick_state["state"],
            "camera_pick_step": self.camera_pick_state["step"],
            "camera_pick_reason": self.camera_pick_state["reason"],
            "camera_pick_last": self.camera_pick_state["last"],
            "camera_pick_target": self.camera_pick_state.get("target", "disc"),
            "camera_pick_verified": self._camera_pick_verified(),
            "camera_mold_verified": self._camera_pick_verified("mold"),
            "camera_mold_wizard": self.camera_mold_wizard.state(),
            **self.processes.status(),
            "go_to": dict(self._go_to_state),
            "camera_pick_wizard": self.camera_pick_wizard.state(),
            "calibration_check": self.calibration_check.state(),
            "camera_combined_wizard": self.camera_combined_wizard.state(),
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
        # Re-check, new abort generation, job cancel and flag clear are one
        # step under _command_lock: a task claimed before it refuses RESET; a
        # start accepted before it but not yet claimed is refused by the new
        # generation (and by the cancelled job), so RESET cannot be lost.
        cancelled = None
        with self._command_lock:
            owner = self._command_owner
            task_started = owner is None and self._task_thread_active()
            if owner is None and not task_started:
                self._abort_epoch = object()
                # An armed (waiting) EXPORT/IMPORT is cancelled by RESET so the
                # cell cannot start later from a process the operator believes is reset.
                cancelled = self.mqtt_workflow.cancel("operator_reset")
                self._task_abort.clear()
        if owner is not None:
            self._gui_log(f"Cannot reset while a {owner[0]} command owns the robot ({owner[1]})")
            return False
        if task_started:
            self._gui_log("Cannot reset while a task thread is still active")
            return False
        self._report_mqtt_cancel(cancelled, "operator_reset", update_process_state=False)
        if self.process_state.reset("Ready").changed:
            self._emit_status(force=True)
        self.processes.on_reset()
        self._emit_status(force=True)
        self._gui_log("Task state reset -> IDLE")
        return True

    def request_abort(self):
        # Order matters for a racing start (_start_task_thread): flag (fast
        # stop for a running task), new generation, cancel the job, then the
        # flag again so a start that cleared the flag after accepting still
        # sees it. No lock: ABORT never waits for _command_lock.
        self._task_abort.set()
        self._abort_epoch = object()
        self.cancel_mqtt_process("operator_abort")
        self._task_abort.set()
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
    # Robot command arbitration (one owner: task, manual command or jog)
    # ------------------------------------------------------------------
    def _command_conflict(self, kind):
        """Why a new ``kind`` request ("task", "manual", "jog", "arm") must be
        rejected, or ``None``. Caller holds _command_lock."""
        owner = self._command_owner
        if owner is not None:
            label = "a sequence task" if owner[0] == "task" else "a manual command"
            return f"{label} is active ({owner[1]})"
        if kind != "jog":
            with self._jog_lock:
                jog_active = self.jog_joint_id is not None or self.jog_linear_axis is not None
                stop_pending = self._jog_stop_pending
            if jog_active:
                return "a jog is active (release the jog button first)"
            if stop_pending:
                return "the previous jog stop was not published (release the jog button or press Stop jog)"
        if kind in ("jog", "manual") and self.mqtt_workflow.is_active():
            return "an EXPORT/IMPORT job is armed or running (ABORT/RESET first)"
        return None

    def _try_acquire_command(self, kind, name, mqtt_job=False):
        """Claim the robot for a "task" or "manual" command.

        ``mqtt_job`` marks the task start of an EXPORT/IMPORT job's trigger;
        every other task is refused while such a job is armed or running.

        Returns ``(token, None)`` or ``(None, reason)``; the caller logs the
        reason (nothing is logged while _command_lock is held).
        """
        with self._command_lock:
            reason = self._command_conflict(kind)
            if reason is None and kind == "task" and self._task_thread_active():
                reason = "another task is running"
            if reason is None and kind == "task" and not mqtt_job and self.mqtt_workflow.is_active():
                # Only the armed job's own trigger may start a task (also Run AB).
                reason = "an EXPORT/IMPORT job is armed or running (ABORT/RESET first)"
            if reason is not None:
                return None, reason
            token = (kind, str(name), object())
            self._command_owner = token
            return token, None

    def _release_command(self, token):
        """Release ``token`` if it still owns the robot (a late release is a no-op)."""
        with self._command_lock:
            if self._command_owner is token:
                self._command_owner = None

    def _claim_command(self, kind, name, mqtt_job=False):
        """``_try_acquire_command`` that logs a rejection; returns the token or None."""
        token, reason = self._try_acquire_command(kind, name, mqtt_job)
        if token is None:
            self._gui_log(f"{name} rejected: {reason}")
        return token

    def _begin_claimed(self, token, begin):
        """Run ``begin()`` (the _begin_manual_command gate) for a claimed command.

        The claim is released if the gate rejects the command or raises.
        """
        try:
            began = begin()
        except BaseException:
            self._release_command(token)
            raise
        if not began:
            self._release_command(token)
        return began

    def _start_command_worker(self, token, target, thread_name):
        """Start a command worker; the claim is released if the thread cannot start."""
        try:
            threading.Thread(target=target, daemon=True, name=thread_name).start()
        except BaseException:
            self._release_command(token)
            raise

    # ------------------------------------------------------------------
    # Jog
    #
    # Every read/write of the jog state and every JogJoint publication runs
    # under self._jog_lock, so once stop_jog() returns no stale non-zero
    # JogJoint can follow until a new jog_joint() passes all gates again.
    # A published zero is a command only: it is not proof that the robot
    # stopped and it is not an emergency stop.
    #
    # Binding contract: _publish_jog_velocities() is called with _jog_lock
    # held. Implementations must be non-blocking and must not log or call
    # back into the application (threading.Lock is not reentrant).
    # ------------------------------------------------------------------
    def _stop_jog_locked(self):
        """Clear the jog and attempt one zero JogJoint (caller holds _jog_lock).

        Returns ``None`` when the zero was published, else the exception. A
        failed zero latches a pending stop: new jogs are rejected and the zero
        is retried by the jog timer (bounded) until one is published.
        """
        self.jog_joint_id = None
        self.jog_velocity = 0.0
        self.jog_linear_axis = None
        self.jog_linear_velocity = 0.0
        self._jog_linear_scale = 1.0
        self._jog_frame_future = None
        self._jog_frame_ready = False
        self._jog_session = None
        error = self._publish_jog_zero_locked()
        if error is not None:
            self._jog_stop_pending = True
            self._jog_zero_retries_left = _JOG_ZERO_RETRY_TICKS
            return error
        self._jog_stop_pending = False
        self._jog_zero_retries_left = 0
        return None

    def _publish_jog_zero_locked(self):
        """Zero JogJoint, and zero JogLinear once a Cartesian jog was ever used.
        Both are always attempted; returns the first exception or None."""
        error = None
        if self._linear_jog_used:
            try:
                self._publish_jog_linear_velocities([0.0, 0.0, 0.0])
            except Exception as exc:
                error = exc
        try:
            self._publish_jog_velocities([0.0] * 7)
        except Exception as exc:
            error = error or exc
        return error

    def _retry_pending_zero_locked(self):
        """One bounded retry of a pending zero (caller holds _jog_lock).

        Returns ``"zero_published"``, ``"retries_exhausted"`` or ``None``.
        """
        if not self._jog_stop_pending or self._jog_zero_retries_left <= 0:
            return None
        self._jog_zero_retries_left -= 1
        if self._publish_jog_zero_locked() is not None:
            return "retries_exhausted" if self._jog_zero_retries_left == 0 else None
        self._jog_stop_pending = False
        self._jog_zero_retries_left = 0
        return "zero_published"

    @staticmethod
    def _jog_zero_failure_text(error):
        return (
            f"zero JogJoint publish failed ({type(error).__name__}: {error}); "
            "jog stop NOT published - new jog blocked, zero retried. "
            "Check the robot / Teach Pendant."
        )

    def _jog_event_messages(self, event, joint, zero_error, publish_error):
        """``(info, warning)`` texts for a jog event; built outside _jog_lock."""
        if event == "zero_published":
            return "Jog stop: pending zero JogJoint published (command only; robot stop not confirmed)", None
        if event == "retries_exhausted":
            return None, (
                "Jog stop: zero JogJoint retries exhausted; jog stays blocked until a zero is "
                "published (release the jog button or press Stop jog). Check the robot / Teach Pendant."
            )
        reason = {
            "app_disabled": "APP is disabled",
            "deadman": f"no keep-alive for {JOG_DEADMAN_SEC:.1f} s (dead-man)",
            "publish_failed": f"jog publish failed ({type(publish_error).__name__}: {publish_error})",
            "frame_rejected": "the controller did not confirm the BASE jogging frame",
            "frame_timeout": f"no BASE jogging-frame confirmation within {JOG_FRAME_SELECT_TIMEOUT_SEC:.1f} s",
            "singular": "near a singular pose (condition >= 30): use joint jog to move away",
            "no_feedback": "no fresh joint feedback for the singularity check",
        }[event]
        label = f"J{joint + 1}" if isinstance(joint, int) else str(joint)
        text = f"Jog {label} cancelled: {reason}"
        if zero_error is not None:
            return None, text + "; " + self._jog_zero_failure_text(zero_error)
        if event == "publish_failed":
            return None, text + " (zero JogJoint sent)"
        return text + " (zero JogJoint sent)", None

    def _report_jog_event(self, event, joint, zero_error=None, publish_error=None):
        """Log a jog event after _jog_lock is released. Never raises."""
        try:
            info, warning = self._jog_event_messages(event, joint, zero_error, publish_error)
        except Exception:
            info, warning = None, f"Jog event {event}: message formatting failed"
        for log, text in ((self._gui_log, info), (self._log_warning, warning)):
            if text:
                try:
                    log(text)
                except Exception:
                    pass  # a logging failure must never end the executor spin thread

    def publish_jog(self):
        """Jog timer callback (10 ms). Never raises: an exception escaping a
        timer callback ends the rclpy executor's spin thread."""
        event = zero_error = publish_error = None
        with self._jog_lock:
            joint = self.jog_joint_id
            axis = self.jog_linear_axis
            if axis is not None:
                joint = self._linear_jog_label(axis, self.jog_linear_velocity)
                event, zero_error, publish_error = self._publish_linear_jog_locked()
            elif joint is None:
                event = self._retry_pending_zero_locked()
            elif not self.app_enabled:
                event, zero_error = "app_disabled", self._stop_jog_locked()
            elif time.monotonic() - self._jog_keepalive_monotonic > JOG_DEADMAN_SEC:
                # Dead-man: the GUI refreshes the keep-alive while the button is
                # held. A missed release, a frozen GUI or a lost focus stops the jog.
                event, zero_error = "deadman", self._stop_jog_locked()
            else:
                try:
                    jsvel = [0.0] * 7
                    jsvel[joint] = float(self.jog_velocity)
                    self._publish_jog_velocities(jsvel)
                except Exception as exc:  # fail closed
                    event, publish_error = "publish_failed", exc
                    zero_error = self._stop_jog_locked()
        if event is not None:
            self._report_jog_event(event, joint, zero_error, publish_error)

    @staticmethod
    def _linear_jog_label(axis, velocity):
        return f"{'XYZ'[int(axis)]}{'+' if float(velocity) >= 0.0 else '-'}"

    def _publish_linear_jog_locked(self):
        """One jog-timer tick of a Cartesian jog (caller holds _jog_lock).

        Returns ``(event, zero_error, publish_error)``. Velocity is published
        only after this jog's SelectJoggingFrame(BASE) answered success.
        """
        if not self.app_enabled:
            return "app_disabled", self._stop_jog_locked(), None
        if time.monotonic() - self._jog_keepalive_monotonic > JOG_DEADMAN_SEC:
            return "deadman", self._stop_jog_locked(), None
        if not self._jog_frame_ready:
            future = self._jog_frame_future
            if future is not None and future.done():
                try:
                    confirmed = bool(getattr(future.result(), "success", False))
                except Exception:
                    confirmed = False
                if not confirmed:
                    return "frame_rejected", self._stop_jog_locked(), None
                self._jog_frame_ready = True
            elif time.monotonic() > self._jog_frame_deadline:
                return "frame_timeout", self._stop_jog_locked(), None
            else:
                return None, None, None  # waiting for the frame: publish nothing
        try:
            vel = [0.0, 0.0, 0.0]
            vel[self.jog_linear_axis] = float(self.jog_linear_velocity) * float(self._jog_linear_scale)
            self._publish_jog_linear_velocities(vel)
        except Exception as exc:  # fail closed
            return "publish_failed", self._stop_jog_locked(), exc
        return None, None, None

    def _publish_jog_linear_velocities(self, vel):
        """Binding: publish one kr_msgs/JogLinear (vel mm/s, rot 0). Called with
        _jog_lock held: must be non-blocking, must not log or call back."""
        raise RuntimeError("this backend has no Cartesian jog publisher")

    def _linear_jog_scale_now(self):
        """``(scale, event)`` from the current joints; computed outside any lock."""
        if not self._joint_state_is_fresh():
            return 0.0, "no_feedback"
        chain = self._kinematics_chain()
        if chain is None:
            return 0.0, "no_feedback"
        try:
            condition = chain.singularity(np.radians(self.get_current_joint())).condition_number
        except Exception:
            return 0.0, "no_feedback"
        scale = singularity_speed_scale(condition)
        return scale, (None if scale > 0.0 else "singular")

    def jog_linear(self, axis, velocity_mm_s):
        """Press-and-hold Cartesian jog along BASE X/Y/Z (S5)."""
        try:
            axis = int(axis)
            velocity = float(velocity_mm_s)
        except (TypeError, ValueError):
            self._gui_log("Cartesian jog rejected: invalid axis or speed")
            return False
        label = self._linear_jog_label(axis if 0 <= axis < 3 else 0, velocity)
        rejected = None
        if not 0 <= axis < 3 or not math.isfinite(velocity) or velocity == 0.0:
            rejected = "Cartesian jog rejected: invalid axis or speed"
        elif self.jog_frame_client is None or self.jog_frame_request_factory is None:
            rejected = "Cartesian jog rejected: not available on this backend"
        if rejected:
            self._gui_log(rejected)
            return False
        velocity = max(-MAX_LINEAR_JOG_SPEED_MM_S, min(MAX_LINEAR_JOG_SPEED_MM_S, velocity))
        scale, scale_event = self._linear_jog_scale_now()
        if scale_event is not None:
            self._gui_log(f"Cartesian jog {label} rejected: " + (
                "near a singular pose (condition >= 30); use joint jog to move away"
                if scale_event == "singular" else "no fresh joint feedback / kinematics model"))
            return False
        accepted = False
        session = object()
        with self._command_lock:
            conflict = self._command_conflict("jog")
            if conflict is not None:
                rejected = f"Jog rejected: {conflict}"
            else:
                with self._jog_lock:
                    if self._jog_stop_pending:
                        rejected = (
                            "Jog rejected: the previous jog stop was not published; "
                            "release the jog button or press Stop jog"
                        )
                    elif not self.app_enabled:
                        rejected = "Jog rejected: APP is disabled"
                    elif self._motion_busy:
                        rejected = "Jog rejected: robot motion command is active"
                    elif self.jog_joint_id is not None or self.jog_linear_axis is not None:
                        rejected = "Jog rejected: another jog is active (release it first)"
                    else:
                        now = time.monotonic()
                        self._jog_keepalive_monotonic = now
                        self._jog_session = session
                        self.jog_linear_axis = axis
                        self.jog_linear_velocity = velocity
                        self._jog_linear_scale = scale
                        self._jog_frame_future = None
                        self._jog_frame_ready = False
                        self._jog_frame_deadline = now + JOG_FRAME_SELECT_TIMEOUT_SEC
                        self._linear_jog_used = True
                        accepted = True
        if rejected:
            self._gui_log(rejected)
            return False
        # Ask for BASE every time a jog starts: the pendant may have changed it.
        future = error = None
        try:
            future = self.jog_frame_client.call_async(self.jog_frame_request_factory(ref=JOGGING_FRAME_BASE))
        except Exception as exc:
            error = exc
        zero_error = None
        with self._jog_lock:
            if self._jog_session is session:
                if future is None:
                    zero_error = self._stop_jog_locked()
                else:
                    self._jog_frame_future = future
        if error is not None:
            self._report_jog_event("frame_rejected", label, zero_error)
            return False
        self._gui_log(f"Jog {label}: {velocity:.1f} mm/s in BASE (after BASE frame confirmation)")
        return accepted

    def jog_linear_keepalive(self, axis):
        """Dead-man refresh for a held Cartesian jog, plus the singularity slow-down."""
        scale, scale_event = self._linear_jog_scale_now()
        event = zero_error = None
        alive = False
        label = None
        with self._jog_lock:
            if self.jog_linear_axis is not None and int(axis) == self.jog_linear_axis:
                label = self._linear_jog_label(self.jog_linear_axis, self.jog_linear_velocity)
                if scale_event is not None:
                    event, zero_error = scale_event, self._stop_jog_locked()
                else:
                    self._jog_keepalive_monotonic = time.monotonic()
                    self._jog_linear_scale = scale
                    alive = True
        if event is not None:
            self._report_jog_event(event, label, zero_error)
        return alive

    def jog_joint(self, joint, velocity):
        rejected = None
        accepted = False
        # Arbitration and the jog gates are one atomic step (lock order
        # _command_lock -> _jog_lock): no task or manual command can be
        # accepted between the ownership check and the jog state write.
        with self._command_lock:
            conflict = self._command_conflict("jog")
            if conflict is not None:
                rejected = f"Jog rejected: {conflict}"
            else:
                with self._jog_lock:
                    if self._jog_stop_pending:
                        rejected = (
                            "Jog rejected: the previous jog stop was not published; "
                            "release the jog button or press Stop jog"
                        )
                    elif not self.app_enabled:
                        rejected = "Jog rejected: APP is disabled"
                    elif self._motion_busy:
                        rejected = "Jog rejected: robot motion command is active"
                    elif self.jog_linear_axis is not None:
                        rejected = "Jog rejected: a Cartesian jog is active (release it first)"
                    elif 0 <= int(joint) < 7:
                        joint_index, velocity_value = int(joint), float(velocity)
                        self._jog_keepalive_monotonic = time.monotonic()
                        self.jog_joint_id = joint_index
                        self.jog_velocity = velocity_value
                        accepted = True
        if rejected:
            self._gui_log(rejected)
        elif accepted:
            self._gui_log(f"Jog J{joint + 1}: {velocity}")

    def jog_keepalive(self, joint):
        """Refresh the jog dead-man while the operator still holds the button."""
        with self._jog_lock:
            if self.jog_joint_id is not None and int(joint) == self.jog_joint_id:
                self._jog_keepalive_monotonic = time.monotonic()
                return True
        return False

    def stop_jog(self):
        with self._jog_lock:
            was_pending = self._jog_stop_pending
            error = self._stop_jog_locked()
        try:
            if error is not None and not was_pending:
                self._log_warning("Jog stop: " + self._jog_zero_failure_text(error))
            elif error is None and was_pending:
                self._gui_log("Jog stop: pending zero JogJoint published (command only; robot stop not confirmed)")
        except Exception:
            pass  # Stop never raises because of logging

    # ------------------------------------------------------------------
    # Cartesian XYZ step using MoveLinear
    # ------------------------------------------------------------------
    def _wait_linear_target(self, target_pos, timeout_sec):
        return self.motion_controller.wait_for_linear_arrival(target_pos, timeout_sec)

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

    # Manual commands claim the robot *before* _begin_manual_command, so a
    # rejected request never clears the ABORT of a command that is running,
    # and release it as soon as their robot command returns.
    def move_linear_pose(self, pos, rot, speed_mm_s=DEFAULT_PHASE1_CARTESIAN_SPEED_MM_S, name="MoveLinear"):
        token = self._claim_command("manual", name)
        if token is None:
            return False
        if not self._begin_claimed(token, lambda: self._begin_manual_command(name)):
            return False

        def worker():
            try:
                ok, reason = self._execute_linear_target(pos, rot, speed_mm_s, name)
            finally:
                self._release_command(token)
            if ok:
                self._gui_log(f"✓ {name}: arrived")
            else:
                self._gui_log(f"✗ {name} failed: {reason}")

        self._start_command_worker(token, worker, "move-linear-pose-worker")
        return True

    def cartesian_step(self, dx_mm=0.0, dy_mm=0.0, dz_mm=0.0, speed_mm_s=20.0, mode="linear",
                       joint_speed_deg_s=None):
        """XYZ step in BASE. ``mode="linear"``: MoveLinear (controller IK) with
        the S3 pre-send checks. ``mode="joint"``: S4 IK -> MoveJoint step,
        available only with a validated tool offset (see _execute_joint_step)."""
        joint_mode = str(mode).strip().lower() == "joint"
        token = self._claim_command("manual", "XYZ step")
        if token is None:
            return False
        if not self._begin_claimed(token, lambda: self._begin_manual_command("XYZ step")):
            return False
        delta = (float(dx_mm), float(dy_mm), float(dz_mm))
        joint_speed = float(joint_speed_deg_s if joint_speed_deg_s is not None else DEFAULT_MOTION_RATE)

        def worker():
            notes = []
            try:
                if joint_mode:
                    ok, reason = self._execute_joint_step(delta, joint_speed, notes)
                else:
                    ok, reason = self._execute_linear_delta(dx_mm, dy_mm, dz_mm, speed_mm_s, notes)
            finally:
                self._release_command(token)
            label = f"XYZ {'joint ' if joint_mode else ''}step ({dx_mm:+.1f}, {dy_mm:+.1f}, {dz_mm:+.1f}) mm"
            for note in notes:
                self._gui_log(f"{label}: {note}")
            if ok:
                self._gui_log(f"✓ {label} arrived")
            else:
                self._gui_log(f"✗ {label} failed: {reason}")

        self._start_command_worker(token, worker, "cartesian-step-worker")
        return True

    # ------------------------------------------------------------------
    # Manual "Đi tới" J1-J7 / XYZ (spec 2026-12-11-manual-go-to)
    # ------------------------------------------------------------------
    def go_to_joints(self, target, speed, start_joints):
        """MoveJoint to seven typed angles. ``start_joints``: the joints shown when the operator pressed.

        Returns ``(ok, reason)`` of the request; the outcome is ``go_to`` in the status.
        """
        ok, reason = check_joint_target(target, speed)
        start = self._finite_list(start_joints, 7)
        if ok and start is None:
            ok, reason = False, "chưa có góc khớp lúc bấm"
        if not ok:
            return self._go_to_refuse(reason)
        target = [float(v) for v in target]

        def body():
            reason = self._go_to_ready()
            if reason:
                return False, reason
            moved = max(abs(a - b) for a, b in zip(self.get_current_joint(), start))
            if moved > GO_TO_START_TOL_DEG:
                return False, f"robot đã bị dời {moved:.2f}° từ lúc bấm"
            return self._execute_move(target, float(speed), "Đi tới góc khớp")

        return self._start_go_to("joints", body)

    def go_to_xyz(self, target, speed, start_pos, start_rot):
        """MoveLinear (BASE, orientation kept) to a typed XYZ, in one or two legs.

        ``start_pos`` / ``start_rot``: the controller TCP when the operator pressed.
        Returns ``(ok, reason)`` of the request; the outcome is ``go_to`` in the status.
        """
        ok, reason = check_xyz_target(start_pos, target, speed)
        rot = self._finite_list(start_rot, 3)
        if ok and rot is None:
            ok, reason = False, "chưa có hướng tool lúc bấm"
        if not ok:
            return self._go_to_refuse(reason)
        start = [float(v) for v in start_pos]
        legs = plan_legs(start, target)

        def leg(index):
            """Send leg ``index`` after the gates; the path check covers every leg still to run."""
            reason = self._go_to_ready()
            if reason:
                return False, reason
            pose = self.get_current_tcp_pose()
            if pose is None:
                return False, "chưa có vị trí TCP"
            points = [list(pose["pos"]), *(list(p) for p in legs[index:])]
            deltas = [[b - a for a, b in zip(p, q)] for p, q in zip(points, points[1:])]
            check = self._go_to_path_check(self.get_current_joint(), deltas)
            if not check.ok:
                return False, f"đường đi không an toàn: {check.reason}"
            # The path check takes time: look at the robot again right before sending.
            reason = self._go_to_ready(settle=False)
            pose = self.get_current_tcp_pose()
            if reason or pose is None:
                return False, reason or "chưa có vị trí TCP"
            expected = start if index == 0 else legs[index - 1]
            off = max(abs(a - b) for a, b in zip(pose["pos"], expected))
            turned = max(abs(self._wrapped_angle_error_deg(a, b)) for a, b in zip(pose["rot"], rot))
            if off > GO_TO_START_TOL_MM or turned > GO_TO_START_TOL_DEG + (0.5 if index else 0.0):
                return False, f"robot đã bị dời ({off:.2f} mm, {turned:.2f}°)"
            if self._task_abort.is_set():
                return False, "đã bấm DỪNG TÁC VỤ"
            chosen = min(float(speed), XYZ_NEAR_SINGULAR_SPEED_MM_S) if check.near_singular else float(speed)
            return self._execute_linear_target(legs[index], rot, chosen, f"Đi tới XYZ - đoạn {index + 1}/{len(legs)}",
                                               PHASE1_LINEAR_NO_PROGRESS_TIMEOUT_SEC)

        def body():
            for index in range(len(legs)):
                ok, reason = leg(index)
                if not ok:
                    return False, f"đoạn {index + 1}/{len(legs)}: {reason}"
            return True, ""

        return self._start_go_to("xyz", body)

    @staticmethod
    def _finite_list(values, size):
        try:
            out = [float(v) for v in values]
        except (TypeError, ValueError):
            return None
        return out if len(out) == size and all(math.isfinite(v) for v in out) else None

    def _go_to_path_check(self, joints_deg, deltas_mm):
        chain = self._kinematics_chain()
        if chain is None:
            return SimpleNamespace(ok=False, reason=f"kinematics model unavailable ({self._kinematics_error})",
                                   near_singular=False)
        return check_linear_path(chain, joints_deg, deltas_mm, max_samples=GO_TO_PATH_SAMPLES)

    def _go_to_ready(self, settle=True):
        """Why the robot may not be commanded now, or ""."""
        return "ĐIỀU KHIỂN đang tắt" if not self.app_enabled else self._robot_still(settle)

    def _robot_still(self, settle=True):
        """Why the robot's pose cannot be trusted as standing still now, or ""."""
        if settle and not self.motion_controller.wait_until_settled(timeout_sec=XYZ_SETTLE_TIMEOUT_SEC):
            return "robot chưa đứng yên hoặc mất dữ liệu khớp"
        if not self._joint_state_is_fresh():
            return "mất dữ liệu khớp"
        if self._tcp_pose_age() > XYZ_POSE_MAX_AGE_SEC:
            return f"vị trí TCP cũ hơn {XYZ_POSE_MAX_AGE_SEC:g} s"
        return ""

    def _go_to_refuse(self, reason):
        self._gui_log(f"Đi tới bị từ chối: {reason}")
        return False, reason

    def _set_go_to(self, state, reason="", kind=None):
        previous = self._go_to_state
        self._go_to_state = {"seq": previous["seq"] + (1 if state == "running" else 0),
                             "kind": previous["kind"] if kind is None else kind, "state": state, "reason": reason}
        self._emit_status(force=True)

    def _start_go_to(self, kind, body):
        if not self.app_enabled:
            return self._go_to_refuse("ĐIỀU KHIỂN đang tắt")
        token, conflict = self._try_acquire_command("manual", "Đi tới")
        if token is None:
            return self._go_to_refuse(conflict)
        if not self._begin_claimed(token, lambda: self._begin_manual_command("Đi tới")):
            return False, "đang có tác vụ khác"
        self._xyz_hold = None  # a later XYZ step must not reuse an older commanded orientation

        def worker():
            try:
                ok, reason = body()
            except Exception as exc:  # never leave the GUI waiting
                ok, reason = False, f"{type(exc).__name__}: {exc}"
            finally:
                self._release_command(token)
            self._gui_log("✓ Đi tới: đã tới nơi" if ok else f"✗ Đi tới: {reason}")
            self._set_go_to("done" if ok else "failed", "" if ok else reason)

        self._set_go_to("running", kind=kind)
        self._start_command_worker(token, worker, "go-to-worker")
        return True, ""

    # ------------------------------------------------------------------
    # XYZ pre-send checks (S3) and joint-space step (S4)
    # ------------------------------------------------------------------
    def _kinematics_chain(self):
        """The nominal KR810 model, or None (then every XYZ step is refused)."""
        if self._kinematics is None and self._kinematics_error is None:
            try:
                self._kinematics = load_kr810_chain()
            except Exception as exc:  # fail closed: no model, no XYZ motion
                self._kinematics_error = f"{type(exc).__name__}: {exc}"
        return self._kinematics

    def _tcp_pose_age(self):
        last = self._last_system_state_monotonic
        return time.monotonic() - last if last > 0.0 else math.inf

    def _xyz_linear_plan(self, delta, notes, chosen):
        """Pre-send hook for MotionController.move_linear_delta (runs under the
        motion lock): fresh pose, singularity guard, orientation hold."""
        held = self._xyz_hold

        def plan(current_pos, current_rot, target_pos):
            age = self._tcp_pose_age()
            if age > XYZ_POSE_MAX_AGE_SEC:
                return False, f"controller TCP is {age:.2f} s old (max {XYZ_POSE_MAX_AGE_SEC:.1f} s)", None, None
            if not self._joint_state_is_fresh():
                return False, "no fresh joint feedback for the singularity check", None, None
            chain = self._kinematics_chain()
            if chain is None:
                return False, f"kinematics model unavailable ({self._kinematics_error})", None, None
            check = check_linear_step(chain, self.get_current_joint(), delta)
            if not check.ok:
                return False, f"singularity guard: {check.reason}", None, None
            speed_limit = None
            if check.near_singular:
                speed_limit = XYZ_NEAR_SINGULAR_SPEED_MM_S
                notes.append(
                    f"near a singular pose (condition {check.worst_condition:.0f} >= 17): "
                    f"speed limited to {XYZ_NEAR_SINGULAR_SPEED_MM_S:.0f} mm/s"
                )
            rotation = list(current_rot)
            if held is not None:
                held_pos, held_rot = held
                position_error = max(abs(a - b) for a, b in zip(current_pos, held_pos))
                rotation_error = max(abs(self._wrapped_angle_error_deg(a, b)) for a, b in zip(current_rot, held_rot))
                if position_error <= XYZ_HOLD_POSITION_MM and rotation_error <= XYZ_HOLD_ROTATION_DEG:
                    rotation = list(held_rot)  # never re-command a drifting measured RPY
            chosen["target"] = (list(target_pos), rotation)
            return True, "", rotation, speed_limit

        return plan

    def _execute_linear_delta(self, dx_mm, dy_mm, dz_mm, speed_mm_s, notes=None):
        notes = [] if notes is None else notes
        if not self.motion_controller.wait_until_settled(timeout_sec=XYZ_SETTLE_TIMEOUT_SEC):
            self._xyz_hold = None
            return False, "robot is not settled (still moving or no fresh joint feedback)"
        chosen = {}
        delta = (float(dx_mm), float(dy_mm), float(dz_mm))
        ok, reason = self.motion_controller.move_linear_delta(
            dx_mm, dy_mm, dz_mm, speed_mm_s, plan=self._xyz_linear_plan(delta, notes, chosen)
        )
        self._xyz_hold = chosen.get("target") if ok else None
        return ok, reason

    def joint_step_availability(self):
        """``(available, reason)`` for the S4 joint-space XYZ mode."""
        if self._joint_step_disabled_reason:
            return False, self._joint_step_disabled_reason
        if self.tool_offset_mm is None:
            return False, (
                "needs the tool offset from a passing S2 model validation "
                "(set KR810_TOOL_OFFSET_MM, e.g. \"0,0,182.5\")"
            )
        if self._kinematics_chain() is None:
            return False, f"kinematics model unavailable ({self._kinematics_error})"
        return True, ""

    def _execute_joint_step(self, delta, speed_deg_s, notes):
        """S4: IK target for the XYZ step, checked, then the existing MoveJoint.

        Gates before anything is sent: validated tool offset configured; robot
        settled; live direct KORD; fresh controller TCP; the model TCP at the
        current joints within JOINT_STEP_MODEL_TOLERANCE_MM of the controller
        TCP; and every plan_joint_step gate. After KORD-confirmed arrival the
        controller TCP must lie within JOINT_STEP_ARRIVAL_CHECK_MM of the
        intended target, otherwise the mode is disabled for this session.
        """
        available, reason = self.joint_step_availability()
        if not available:
            return False, f"joint-space XYZ unavailable: {reason}"
        if not self.motion_controller.wait_until_settled(timeout_sec=XYZ_SETTLE_TIMEOUT_SEC):
            return False, "robot is not settled (still moving or no fresh joint feedback)"
        if not self.kord_feedback_live(max_age_sec=KORD_ARRIVAL_MAX_AGE_SEC):
            return False, "joint-space XYZ needs live direct KORD joint feedback"
        if self._tcp_pose_age() > XYZ_POSE_MAX_AGE_SEC:
            return False, f"controller TCP is older than {XYZ_POSE_MAX_AGE_SEC:.1f} s"
        pose = self.get_current_tcp_pose()
        if pose is None:
            return False, "controller TCP unavailable"
        chain = self._kinematics_chain()
        joints = self.get_current_joint()
        error = model_position_error_mm(chain, joints, pose["pos"], self.tool_offset_mm)
        if not error <= JOINT_STEP_MODEL_TOLERANCE_MM:
            return False, (
                f"model and controller disagree by {error:.2f} mm at the current pose "
                f"(max {JOINT_STEP_MODEL_TOLERANCE_MM:.1f} mm): re-run the S2 validation"
            )
        plan = plan_joint_step(
            chain, joints, delta,
            max_joint_change_deg=JOINT_STEP_MAX_JOINT_CHANGE_DEG,
            limit_margin_deg=JOINT_STEP_LIMIT_MARGIN_DEG,
            max_deviation_mm=JOINT_STEP_MAX_DEVIATION_MM,
            max_rotation_deviation_deg=JOINT_STEP_MAX_ROTATION_DEVIATION_DEG,
        )
        if not plan.ok:
            return False, f"joint step refused: {plan.reason}"
        notes.append(
            f"IK plan: max joint change {plan.max_joint_change_deg:.2f} deg, line deviation "
            f"{plan.max_deviation_mm:.2f} mm, condition <= {plan.worst_condition:.1f}"
        )
        intended = [float(p) + float(d) for p, d in zip(pose["pos"], delta)]
        speed = max(1.0, min(float(speed_deg_s), JOINT_STEP_MAX_SPEED_DEG_S))
        ok, reason = self._execute_move(list(plan.target_deg), speed, "XYZ joint step")
        if not ok:
            return False, reason
        after = self._fresh_tcp_after(time.monotonic())
        if after is None:
            return False, "arrived (KORD), but no fresh controller TCP to verify the step"
        miss = math.sqrt(sum((a - b) ** 2 for a, b in zip(after["pos"], intended)))
        if miss > JOINT_STEP_ARRIVAL_CHECK_MM:
            self._joint_step_disabled_reason = (
                f"last joint step ended {miss:.1f} mm from its target: model mismatch, "
                "mode disabled until the application restarts"
            )
            return False, self._joint_step_disabled_reason
        return True, ""

    def _fresh_tcp_after(self, since, timeout_sec=1.0):
        """Controller TCP from a SystemState received after ``since`` (the
        KORD-confirmed arrival), or None: an older pose could still be the
        start of the motion and must never be used to judge the step."""
        clock, sleep = self.motion_controller.monotonic, self.motion_controller.sleep
        deadline = clock() + timeout_sec
        while self._last_system_state_monotonic < since:  # state stamps: time.monotonic
            if clock() >= deadline:
                return None
            sleep(0.02)
        return self.get_current_tcp_pose()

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
        token = self._claim_command("manual", name)
        if token is None:
            return False
        if not self._begin_claimed(token, lambda: self._begin_manual_command(name)):
            return False

        def worker():
            try:
                ok, reason = self._execute_move(list(point), speed, name)
            finally:
                self._release_command(token)
            if ok:
                self._gui_log(f"✓ {name} arrived")
                self._gui_completed(name)
                self._mqtt_publish("completed", {"task": name})
            else:
                self._gui_log(f"✗ {name} failed: {reason}")
                self._mqtt_publish("fault", {"task": name, "reason": reason})

        self._start_command_worker(token, worker, f"{name}-worker")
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
        token = self._claim_command("manual", f"Gripper {name}")
        if token is None:
            return False
        if not self._begin_claimed(token, lambda: self._begin_manual_command(f"Gripper {name}")):
            return False

        closing = index == GRIP_OUTPUT_INDEX

        def worker():
            try:
                if closing:     # it may hold an item from now on, whatever the answer
                    self.processes.note_manual_gripper(closing=True)
                ok, reason = self.gripper_pulse_blocking(index, name)
                if ok and not closing:
                    self.processes.note_manual_gripper(closing=False)
            finally:
                self._release_command(token)
            if ok:
                self._gui_log(f"✓ Gripper {name}: {reason}")
            else:
                self._gui_log(f"✗ Gripper {name} failed: {reason}")

        self._start_command_worker(token, worker, f"gripper-{name}")
        return True

    def gripper_open(self):
        return self._start_gripper(RELEASE_OUTPUT_INDEX, "OPEN")

    def gripper_close(self):
        return self._start_gripper(GRIP_OUTPUT_INDEX, "CLOSE")

    # ------------------------------------------------------------------
    # Sequences
    # ------------------------------------------------------------------
    def _start_task_thread(self, worker, name, *, epoch=None, mqtt_job_id=None):
        """Claim the robot and start ``worker`` as the task thread.

        ``epoch`` is the abort generation in which the start was accepted
        (default: now); ``mqtt_job_id`` is set for an EXPORT/IMPORT trigger
        start. After the claim, a stale ABORT flag of an earlier task is
        cleared, then the start is refused if an ABORT/RESET happened since
        acceptance (generation changed) or the job is no longer running.
        Checking after the clear pairs with request_abort's order (flag,
        generation, cancel, flag): any ABORT either refuses this start or
        sets the flag again after the clear, where the task sees it.
        """
        if epoch is None:
            epoch = self._abort_epoch
        if not self.app_enabled:
            self._gui_log(f"{name} rejected: APP is disabled")
            return False
        # Ownership check and claim are atomic, so concurrent starts (GUI and
        # MQTT trigger) can never start two tasks.
        token = self._claim_command("task", name, mqtt_job=mqtt_job_id is not None)
        if token is None:
            return False

        def run():
            try:
                worker()
            finally:
                self._release_command(token)

        try:  # everything between the claim and a running thread releases on failure
            self._task_abort.clear()
            refusal = None
            if self._abort_epoch is not epoch:
                refusal = "ABORT/RESET was requested while the task was starting"
            elif mqtt_job_id is not None:
                flow = self.mqtt_workflow.snapshot()
                if flow["mqtt_flow_state"] != FlowState.ROBOT_TASK.value or flow["mqtt_flow_job_id"] != mqtt_job_id:
                    refusal = f"MQTT job {mqtt_job_id} is no longer running ({flow['mqtt_flow_state']})"
            if refusal is None:
                self._task_thread = threading.Thread(target=run, daemon=True, name=f"task-{name}")
                self._task_thread.start()
        except BaseException:
            self._release_command(token)
            raise
        if refusal is not None:
            self._release_command(token)
            self._refuse_task_start(name, refusal, mqtt_job_id)
            return False
        return True

    def _refuse_task_start(self, name, reason, mqtt_job_id):
        """A start lost its race against ABORT/RESET: no task, no completion."""
        self._gui_log(f"{name} not started: {reason}")
        if mqtt_job_id is None:
            return
        self.cancel_mqtt_process("abort requested before the robot task started", update_process_state=False)
        # Close the trigger's MQTT_ROBOT_TASK; never overwrite a RESET (IDLE)
        # or an already terminal state.
        if phase_of(self.process_state.state) is ProcessPhase.PREFLIGHT:
            self._set_process_state("ABORTED", name, reason)
        self._emit_status(force=True)

    def run_ab(self, pointA, pointB, speed, repeat, loop):
        epoch = self._abort_epoch  # accepted now; a later ABORT/RESET refuses the start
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

        return self._start_task_thread(worker, "Run AB", epoch=epoch)

    # ------------------------------------------------------------------
    # Camera-centred pick, phase 1 (spec docs/superpowers/specs/2026-12-08-camera-pick-design.md)
    # ------------------------------------------------------------------
    def _default_camera_pick_worker(self, cal):
        args = ["--code-dir", VISION_CODE_DIR]
        if cal.focus_absolute is not None:
            args += ["--focus", cal.focus_absolute]
        log = TELEMETRY_DIR.parent / "camera_pick_worker.log"
        return VisionWorkerClient(VISION_WORKER_PYTHON, CAMERA_PICK_WORKER_SCRIPT, args, log_path=log)

    def camera_calibration_path(self, target="disc"):
        return self.camera_mold_calibration_path if target == "mold" else self.camera_pick_calibration_path

    def camera_mold_clearance(self):
        """Release height above the Z gripped in the mold (mm)."""
        try:
            data = json.loads(Path(self.camera_mold_calibration_path).read_text(encoding="utf-8"))
            return float(data.get("drop_clearance_mm", DROP_CLEARANCE_DEFAULT_MM))
        except (OSError, ValueError, TypeError, AttributeError):
            return DROP_CLEARANCE_DEFAULT_MM

    def _camera_pick_calibration(self, target="disc"):
        """``(calibration, None)`` or ``(None, reason)``; re-read on every call."""
        try:
            return load_calibration(self.camera_calibration_path(target)), None
        except CalibrationError as exc:
            return None, str(exc)

    def start_camera_pick_worker(self, block=False):
        """Start the vision worker (model load takes seconds: background unless ``block``)."""
        if not self.camera_pick_enabled or self.camera_pick_measure is not None:
            return
        cal, reason = self._camera_pick_calibration()
        if cal is None:
            self._camera_pick_worker_state = ("error", reason)
            return
        if self._camera_pick_worker_state[0] == "starting":
            return
        if self.camera_pick_state["state"] in ("starting", "running"):
            self._gui_log("Camera pick: cannot restart the vision worker while a camera pick is running")
            return
        self._camera_pick_worker_state = ("starting", "")
        old, self._camera_pick_client = self._camera_pick_client, None
        if old is not None:
            try:
                old.stop()  # release the camera before a new worker opens it
            except Exception:
                pass

        def run():
            try:
                client = self._camera_pick_worker_factory(cal)
                info = client.start(timeout=WORKER_HELLO_TIMEOUT_SEC)
            except WorkerError as exc:
                self._camera_pick_worker_state = ("error", str(exc))
                self._gui_log(f"Camera pick: vision worker failed: {exc}")
            else:
                self._camera_pick_client = client
                self._camera_pick_worker_state = ("ready", f"{info.get('model', '?')} · {info.get('camera', '?')}")
                self._gui_log(f"Camera pick: vision worker ready ({self._camera_pick_worker_state[1]})")
            self._emit_status(force=True)

        if block:
            run()
        else:
            threading.Thread(target=run, daemon=True, name="camera-pick-worker-start").start()

    def camera_pick_worker_info(self):
        state, detail = self._camera_pick_worker_state
        if self.camera_pick_measure is not None:
            state, detail = "ready", "injected camera (offline)"
        elif state == "ready" and (self._camera_pick_client is None or not self._camera_pick_client.alive):
            state, detail = "error", "vision worker stopped (restart it)"
        return {"state": state, "detail": detail}

    def camera_pick_available(self):
        """``(ok, reason)`` for the "Tới vị trí gắp (camera)" command (no motion)."""
        if not self.camera_pick_enabled:
            return False, "feature disabled (set KR810_CAMERA_PICK=1)"
        cal, reason = self._camera_pick_calibration()
        if cal is None:
            return False, f"calibration: {reason}"
        worker = self.camera_pick_worker_info()
        if worker["state"] != "ready":
            return False, f"vision worker {worker['state']}" + (f": {worker['detail']}" if worker["detail"] else "")
        return True, ""

    def camera_pick_overlay(self, disc_pixel=None, live=False):
        """Image positions the GUI draws (camera centre, robot axes, disc, X/Y feet) or None.

        ``live``: the disc comes from the preview (display only). The mm values only hold with the robot at
        the capture Z and tool orientation, so otherwise only the disc marker and a note are returned; the pick
        point uses the robot's current XY (right at the capture pose and at verify poses)."""
        cal, _ = self._camera_pick_calibration()
        if cal is None:
            return None
        note, robot_xy = None, None
        if live and disc_pixel is not None:
            note, robot_xy = self._capture_height_note(cal)
        points = overlay_points(cal, None if note else disc_pixel, robot_xy=robot_xy)
        if note:
            points.update(disc=np.asarray(disc_pixel, float), pose_note=note)
        out = {k: (v.tolist() if hasattr(v, "tolist") else v) for k, v in points.items()}
        out.update(reference_pixel=cal.reference_pixel.tolist(), px_per_mm=cal.px_per_mm.tolist())
        return out

    def _capture_height_note(self, cal):
        """``(note, robot_xy)``: mm read off a photo only hold at the calibration's capture Z and orientation."""
        pose = self.get_current_tcp_pose()
        if pose is None:
            return "chưa có vị trí robot: số mm không hiện", None
        pos, rot = np.asarray(pose["pos"], float), np.asarray(pose["rot"], float)
        dz = abs(pos[2] - cal.capture_tcp[2])
        drot = float(np.max(np.abs((rot - cal.capture_rpy + 180.0) % 360.0 - 180.0)))
        if dz > CAMERA_PICK_POSE_TOL_MM or drot > CAMERA_PICK_POSE_TOL_DEG:
            return "robot không ở độ cao/hướng chụp: số mm không đúng, không hiện", None
        return None, pos[:2]

    def camera_pick_mold_overlay(self, mold_pixel, disc_pixel=None):
        """Display only: where the live preview saw a mold, and its mm from the camera centre when they hold.

        ``{"mold": [x, y], "mold_from_camera_mm": [x, y] | None, "mold_note": str | None,
        "disc_gap_mm": float | None}``. The mm use the mold calibration (its mouth is lower than a disc face).
        """
        mold = np.asarray(mold_pixel, float)
        out = {"mold": mold.tolist(), "mold_from_camera_mm": None, "mold_note": None, "disc_gap_mm": None}
        cal, _ = self._camera_pick_calibration("mold")
        if cal is None:
            out["mold_note"] = "chưa hiệu chuẩn khuôn: chỉ hiện pixel"
            return out
        note, _ = self._capture_height_note(cal)
        if note:
            out["mold_note"] = note
            return out
        centre = np.array(cal.image_size, float) / 2.0
        out["mold_from_camera_mm"] = (np.asarray(cal.mm_per_px, float) @ (centre - mold)).tolist()
        if disc_pixel is not None:
            disc_cal, _ = self._camera_pick_calibration()
            M = np.asarray((disc_cal or cal).mm_per_px, float)
            out["disc_gap_mm"] = float(np.linalg.norm(M @ (np.asarray(disc_pixel, float) - mold)))
        return out

    def camera_pick_preview_place(self):
        """Mold the worker saw on the live preview (display only, never a robot target) or None."""
        client = self._camera_pick_client
        return client.latest_preview_place() if client is not None and client.alive else None

    def camera_pick_set_preview(self, on):
        """Ask the worker for live preview frames (display only); no-op without a worker."""
        client = self._camera_pick_client
        if client is None or not client.alive:
            return
        try:
            client.set_preview(bool(on))
        except WorkerError as exc:
            self._gui_log(f"Camera pick: preview unavailable: {exc}")

    def camera_pick_preview_path(self):
        client = self._camera_pick_client
        return client.latest_preview() if client is not None and client.alive else None

    def camera_pick_preview_pick(self):
        """Disc the worker saw on the live preview (display only, never a robot target) or None."""
        client = self._camera_pick_client
        return client.latest_preview_pick() if client is not None and client.alive else None

    def _camera_pick_frames(self, not_before, frames, background=None):
        """Worker frames; ``background`` = {"image", "rows"} asks for the fixed-background check."""
        if self.camera_pick_measure is not None:
            return self.camera_pick_measure(not_before, frames, background)
        client = self._camera_pick_client
        if client is None:
            raise WorkerError("vision worker is not running")
        try:
            return client.measure(not_before, frames, timeout=WORKER_MEASURE_TIMEOUT_SEC,
                                  background=background)["frames"]
        except WorkerError as exc:
            if not client.alive:
                self._camera_pick_worker_state = ("error", str(exc))
            raise

    def _camera_pick_line_check(self, joints_deg, delta_mm):
        chain = self._kinematics_chain()
        if chain is None:
            return SimpleNamespace(ok=False, reason=f"kinematics model unavailable ({self._kinematics_error})",
                                   worst_condition=float("inf"), near_singular=False)
        return check_linear_step(chain, joints_deg, delta_mm)

    def _camera_pick_path_check(self, joints_deg, deltas_mm):
        chain = self._kinematics_chain()
        if chain is None:
            return SimpleNamespace(ok=False, reason=f"kinematics model unavailable ({self._kinematics_error})",
                                   worst_condition=float("inf"))
        return check_linear_path(chain, joints_deg, deltas_mm)

    def _camera_pick_recording_motion(self):
        return RecordingMotion(self.motion_controller, self.telemetry,
                               get_joints=self.get_current_joint, get_tcp_pose=self.get_current_tcp_pose)

    def _camera_pick_wait_settled(self):
        return self.motion_controller.wait_until_settled(timeout_sec=XYZ_SETTLE_TIMEOUT_SEC)

    def _camera_pick_kord_live(self):
        return self.kord_feedback_live(max_age_sec=KORD_ARRIVAL_MAX_AGE_SEC)

    def _camera_pick_verified(self, target="disc"):
        """``verified`` of the installed calibration (None when missing/invalid); cached per file mtime."""
        try:
            mtime = self.camera_calibration_path(target).stat().st_mtime_ns
        except OSError:
            return None
        cached = self._camera_pick_verified_cache.get(target)
        if cached is None or cached[0] != mtime:
            cal, _ = self._camera_pick_calibration(target)
            cached = self._camera_pick_verified_cache[target] = (mtime, None if cal is None else cal.verified)
        return cached[1]

    def camera_pick_wizard_busy(self):
        return (self.camera_pick_wizard.busy or self.camera_mold_wizard.busy or self.calibration_check.busy
                or self.camera_combined_wizard.busy)

    # ------------------------------------------------------------------ one-pass disc + mold (spec 2026-12-16 §5.2)
    def camera_combined_start(self):
        return self.camera_combined_wizard.start()

    def camera_combined_cancel(self):
        return self.camera_combined_wizard.cancel()

    def camera_combined_set_pick_pose(self):
        return self.camera_combined_wizard.set_pick_pose()

    def camera_combined_capture_reference(self):
        return self.camera_combined_wizard.capture_reference()

    def camera_combined_scale_plan(self):
        w = self.camera_combined_wizard
        moves, reason = w.scale_plan()
        return {"moves": moves, "reason": reason, "duration_s": w.scale_duration_s(moves) if moves else None}

    def camera_combined_measure_scale(self):
        return self.camera_combined_wizard.measure_scale()

    def camera_combined_capture_empty_mold(self):
        return self.camera_combined_wizard.capture_empty_mold()

    def camera_combined_save(self):
        return self.camera_combined_wizard.save()

    # ------------------------------------------------------------------ calibration check (spec 2026-12-16 §5.4/5.5)
    def _camera_pick_compare(self, reference, images, rows):
        """Fixed-background shift of saved photos against ``reference`` (worker; pixels only)."""
        if self.camera_pick_compare is not None:
            return self.camera_pick_compare(reference, images, rows)
        client = self._camera_pick_client
        if client is None or not client.alive:
            raise WorkerError("vision worker is not running")
        return client.compare(reference, images, rows)

    def calibration_check_on_site(self, target="disc"):
        return self.calibration_check.on_site(target)

    def calibration_check_scale_plan(self, target="disc"):
        moves, reason = self.calibration_check.scale_plan(target)
        return {"moves": moves, "reason": reason}

    def calibration_check_scale(self, target="disc"):
        return self.calibration_check.scale(target)

    def calibration_check_repeat(self, target="disc", speed_deg_s=None):
        return self.calibration_check.repeat(target, speed_deg_s)

    def camera_calibration_history(self, target="disc"):
        """``{"rows": [...], "state": ""|"computing"|"ok"|"error: ..."}`` (call refresh to recompute)."""
        h = self._calibration_history[target]
        return {"rows": [dict(r) for r in h["rows"]], "state": h["state"]}

    def camera_calibration_history_refresh(self, target="disc"):
        """Read the backups now; compare their background photos with the current one in the background."""
        from ..camera_pick.history import calibration_history
        rows = calibration_history(self.camera_calibration_path(target))
        h = self._calibration_history[target]
        h["rows"], h["state"] = rows, "computing" if rows else "ok"
        current = rows[-1] if rows and rows[-1]["current"] else None
        older = [r for r in rows if r["background"] and r is not current]
        if current is None or not current["background"] or not older:
            h["state"] = "ok"
            self._emit_status(force=True)
            return True

        def run():
            try:
                results = self._camera_pick_compare(current["background"], [r["background"] for r in older],
                                                    current["rows"])
                for r, res in zip(older, results):
                    r["vs_current"] = res
                current["vs_current"] = {"shift_px": [0.0, 0.0], "match": 1.0}
                state = "ok"
            except Exception as exc:  # noqa: BLE001 - the table still shows the calibrations
                state = f"error: {exc}"
            if h["rows"] is rows:
                h["state"] = state
                self._emit_status(force=True)

        threading.Thread(target=run, daemon=True, name="calibration-history").start()
        return True

    def camera_mold_heights(self):
        """Card "Độ cao thả khi Nhập" (spec 2026-12-16 §5.3): predicted touch, taught touch/release, limits."""
        return self.processes.import_drop_heights()

    def camera_mold_step_height(self, delta_mm):
        """Release height test: 1 mm down/up, from predicted - 5 mm (>= 90) to the approach Z."""
        return self.processes.step_import_height(float(delta_mm))

    def camera_import_save_touch(self):
        return self.processes.save_import_touch()

    def camera_import_save_release(self):
        return self.processes.save_import_release()

    def wizard(self, target="disc"):
        return self.camera_mold_wizard if target == "mold" else self.camera_pick_wizard

    # wizard commands (spec 2026-12-09): the GUI asks for confirmation before every motion step
    def camera_pick_wizard_state(self, target="disc"):
        return self.wizard(target).state()

    def camera_pick_wizard_start(self, target="disc"):
        return self.wizard(target).start()

    def camera_pick_wizard_cancel(self, target="disc"):
        return self.wizard(target).cancel()

    def camera_pick_wizard_set_capture_pose(self, target="disc"):
        return self.wizard(target).set_capture_pose()

    def camera_pick_wizard_set_pick_pose(self, target="disc"):
        return self.wizard(target).set_pick_pose()

    def camera_pick_wizard_capture_reference(self, target="disc"):
        return self.wizard(target).capture_reference()

    def camera_pick_wizard_measure_scale(self, target="disc"):
        return self.wizard(target).measure_scale()

    def camera_pick_wizard_to_capture(self):
        """Mold only: straight up and to the capture pose, so the operator can take the item out."""
        return self.camera_mold_wizard.to_capture()

    def camera_capture_joints(self, target="disc"):
        """``(joints, None)`` of the capture pose the next camera step uses, or ``(None, reason)``.

        An open wizard's draft wins (it may hold a new capture pose); the mold shares the disc's pose.
        """
        wizard = self.wizard(target)
        draft = (wizard.draft or {}) if wizard.active else {}
        joints = (draft.get("capture") or {}).get("joints")
        if joints is not None:
            return [float(v) for v in joints], None
        cal, reason = self._camera_pick_calibration(target)
        if cal is None and target == "mold":
            cal, reason = self._camera_pick_calibration()
        if cal is None:
            return None, f"no calibration: {reason}"
        return [float(v) for v in cal.capture_joints], None

    def camera_pick_to_capture(self, speed_deg_s=None, target="disc"):
        """Operator command: one MoveJoint to the capture pose, then stop (no camera, no gripper).

        Gated like "Về HOME" (manual command: APP ENABLE, one robot owner, no armed job, no running task).
        """
        name = "CAPTURE POSE"
        joints, reason = self.camera_capture_joints(target)
        if joints is None:
            self._gui_log(f"{name} rejected: {reason}")
            return False
        if self.camera_pick_wizard_busy() or self.camera_pick_state["state"] in ("starting", "running"):
            self._gui_log(f"{name} rejected: a camera step is running")
            return False
        if not self.app_enabled:
            self._gui_log(f"{name} rejected: APP is disabled")
            return False
        if speed_deg_s is None:
            speed_deg_s = self.camera_pick_speeds()["joint_deg_s"]
        speed = self._joint_speed_deg_s(speed_deg_s)
        self._gui_log(f"{name}: MoveJoint to the {target} capture pose at {speed:.1f} deg/s")
        return self.move_point(joints, speed, name)

    def camera_pick_wizard_scale_plan(self, target="disc"):
        """The scale moves the next "Đo tỉ lệ" would make (model check only, nothing moves)."""
        wizard = self.wizard(target)
        moves, reason = wizard.scale_plan()
        return {"moves": moves, "reason": reason,
                "duration_s": wizard.scale_duration_s(moves) if moves else None}

    def camera_pick_wizard_save(self, limits=None, target="disc"):
        return self.wizard(target).save(limits)

    def camera_pick_confirm_verified(self, target="disc"):
        return self.wizard(target).confirm_verified()

    def _set_camera_pick(self, state, step="", reason="", last=None, target=None):
        self.camera_pick_state = {"state": state, "step": step, "reason": reason,
                                  "target": target or self.camera_pick_state.get("target", "disc"),
                                  "last": last if last is not None else self.camera_pick_state.get("last")}
        self._emit_status(force=True)

    def camera_pick_speeds(self):
        """Run speeds the next "Tới vị trí gắp (camera)" uses (a copy)."""
        return dict(self._camera_pick_speeds)

    def camera_pick_set_speeds(self, speeds):
        """Operator speeds: validated (refused, never clamped), used from the next run, saved atomically."""
        checked, reason = validate_speeds(dict(speeds) if isinstance(speeds, dict) else speeds)
        if checked is None:
            self._gui_log(f"Camera pick: speeds refused: {reason}")
            return False, reason
        self._camera_pick_speeds = checked
        try:
            save_speeds(self.camera_pick_speeds_path, checked)
        except OSError as exc:
            self._gui_log(f"Camera pick: không lưu được tốc độ: {exc} (vẫn dùng trong phiên này)")
        return True, ""

    def camera_pick_to_grip(self, speeds=None, target="disc"):
        """Operator command: capture pose -> measure -> verify -> approach -> pick, then stop (no grip).

        ``target`` "mold": the same with the empty mold and its calibration ("Thử khuôn").
        ``speeds``: the values the operator confirmed (None = the saved ones); checked again here."""
        name = "Camera mold" if target == "mold" else "Camera pick"
        epoch = self._abort_epoch  # accepted now; a later ABORT/RESET refuses the start
        ok, reason = self.camera_pick_available()
        if not ok:
            self._gui_log(f"{name} rejected: {reason}")
            return False
        speeds, reason = validate_speeds(dict(self._camera_pick_speeds) if speeds is None else
                                         (dict(speeds) if isinstance(speeds, dict) else speeds))
        if speeds is None:
            self._gui_log(f"{name} rejected: {reason}")
            return False
        cal, reason = self._camera_pick_calibration(target)
        if cal is None:
            self._gui_log(f"{name} rejected: calibration: {reason}")
            return False
        if target == "mold" and self.processes.cell.holding:
            self._gui_log(f"{name} rejected: the gripper may hold an item")
            return False
        if self.camera_pick_wizard_busy():
            self._gui_log(f"{name} rejected: a calibration wizard step is running")
            return False
        if not self.app_enabled:
            self._gui_log(f"{name} rejected: APP is disabled")
            return False
        process_state = self._process_snapshot().get("process_state", "IDLE")
        if start_blocked(process_state):
            self._gui_log(f"{name} rejected: process state is {process_state}; press RESET TASK first")
            return False
        if self.mqtt_workflow.is_active():
            self._gui_log(f"{name} rejected: an EXPORT/IMPORT job is armed or running (ABORT/RESET first)")
            return False
        if not self._joint_state_is_fresh():
            self._gui_log(f"{name} rejected: no fresh joint feedback; cannot verify the start pose")
            return False
        candidates = {"HOME": HOME_JOINTS_DEG, "capture pose": list(cal.capture_joints)}
        near, nearest, error = check_start_pose(self.get_current_joint(), candidates, START_POSE_TOLERANCE_DEG)
        if not near:
            self._gui_log(f"{name} rejected: robot is not at a known start pose: {error:.1f}° from {nearest} "
                          f"(limit {START_POSE_TOLERANCE_DEG:.1f}°). Move to HOME or the capture pose first.")
            return False

        def on_event(event):
            if event.kind == "step_changed":
                self._set_camera_pick("running", event.step, event.message)
                self._gui_log(f"{name}: {event.message}")
                self.telemetry.event("step", step=event.step, message=event.message)
            elif event.kind == "measurement":
                self._gui_log(f"{name} [{event.step}]: {event.message}")
                fields = {k: v for k, v in (task.last or {}).items() if k != "step"}
                self.telemetry.event("camera_measurement", step=event.step, **fields)
                self._set_camera_pick("running", event.step, event.message, task.last)

        task = make_camera_task(self, cal, target, self._camera_pick_recording_motion(), speeds, on_event)

        def worker():
            self.telemetry.start_cycle(
                backend=self.backend_name, direction="CAMERA_MOLD" if target == "mold" else "CAMERA_PICK", task=name, mode="manual", process="",
                job_id="", mqtt_timestamps={}, mqtt_route=self.mqtt_flow_config.to_dict(),
                joint_speed=speeds["joint_deg_s"], linear_speed=speeds["linear_mm_s"], home=list(HOME_JOINTS_DEG),
                points={"capture": {"joints": list(cal.capture_joints), "tcp": cal.capture_tcp.tolist()},
                        "pick": {"tcp": cal.pick_tcp.tolist()}},
                start_joints=self.get_current_joint(), master_speed_pct=self._get_master_speed(),
                descent_speed=speeds["descent_mm_s"], speeds=dict(speeds), calibration=cal.created)
            try:
                step, why = self._preflight()
                if step is not None:
                    result_status, result_step, result_reason = "failed", step, why
                else:
                    result = task.run()
                    result_status, result_step, result_reason = result.status, result.step, result.reason
            except Exception as exc:  # never leave the state "running"
                result_status, result_step, result_reason = "failed", "INTERNAL", f"{type(exc).__name__}: {exc}"
            state = {"completed": "done", "aborted": "aborted"}.get(result_status, "error")
            self.wizard(target).last_done_created = cal.created if state == "done" else None
            self._set_camera_pick(state, result_step, result_reason, task.last)
            if state == "done":
                self._gui_log(f"✓ {name}: at the pick position (gripper NOT closed)")
            elif state == "aborted":
                self._gui_log(f"{name} aborted at {result_step}")
            else:
                self._gui_log(f"✗ {name} failed at {result_step}: {result_reason}")
            self.telemetry.end_cycle(result_status, result_step, result_reason)

        self._set_camera_pick("starting", "", "", target=target)
        started = self._start_task_thread(worker, name, epoch=epoch)
        if not started:
            self._set_camera_pick("idle", "", "")
        return started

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
        *,
        _accepted=None,
    ):
        # ``_accepted`` = (abort generation, MQTT job id) captured by the
        # trigger handler before the trigger was classified; a GUI/remote
        # start is accepted here. A later ABORT/RESET refuses the start.
        epoch, mqtt_job_id = _accepted if _accepted is not None else (self._abort_epoch, None)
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

        return self._start_task_thread(worker, route.task_name, epoch=epoch, mqtt_job_id=mqtt_job_id)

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
        # Arming is refused while a jog, task or manual command owns the robot;
        # check and arm are atomic (jog/manual are refused once armed).
        with self._command_lock:
            conflict = self._command_conflict("arm")
            if conflict is None:
                ok, detail = self.mqtt_workflow.arm(
                    process, route, robot_kwargs, timeout_sec=MQTT_CONVOFF_TIMEOUT_SEC
                )
        if conflict is not None:
            self._gui_log(f"MQTT process rejected: {conflict}")
            return False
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
        # Accepted now: any ABORT/RESET from here on refuses this job's start.
        epoch = self._abort_epoch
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
        accepted = (epoch, decision.job_id)
        runner = decision.robot_kwargs.get("runner")    # an operator-built process
        if runner is not None:
            started, reason = runner(accepted)
        else:
            started, reason = self.run_phase1_pick_place(**decision.robot_kwargs, _accepted=accepted), ""
        if not started:
            self._mqtt_fail_flow(reason or f"robot task could not be started after {route.trigger_payload}")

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
        return self._report_mqtt_cancel(self.mqtt_workflow.cancel(reason), reason, update_process_state)

    def _report_mqtt_cancel(self, cancelled, reason, update_process_state=True):
        """Log/state side effects of ``MqttWorkflow.cancel`` (outside any lock)."""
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
        route = self.mqtt_flow_config
        return (f"{MQTT_PREFIX}/command", route.trigger_topic, route.done_topic)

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
        self.processes.load_warehouse()
        if self.mqtt_transport is not None:
            if not self.mqtt_transport.set_subscriptions(self._mqtt_subscriptions()):
                self._gui_log(f"MQTT resubscribe failed: {self.mqtt_transport.last_error}")
        self._gui_log(f"MQTT route updated: {config.describe()}")
        self._emit_status(force=True)
        return True, config.describe()

    # ------------------------------------------------------------------
    # MQTT transport
    # ------------------------------------------------------------------
    def mqtt_test_publish(self, topic, payload):
        """Operator test send (e.g. CONVON/CONVOFF to try the conveyor). Returns ``(ok, message)``.

        Always non-retained. Refused while a process is starting, armed or running:
        the app listens on the trigger topic, so a manual trigger during the armed
        wait would start the robot without an object at the sensor.
        """
        if self.processes.busy():
            return False, "không gửi khi đang có quy trình chạy hoặc chờ"
        if not self.mqtt_connected:
            return False, "chưa kết nối broker"
        try:
            topic = _validate_topic(topic, "topic")
            payload = _validate_payload(payload, "nội dung")
        except MqttFlowConfigError as exc:
            return False, str(exc)
        # QoS 0: an unacknowledged QoS-1 publish is resent by paho after a reconnect,
        # which could deliver a manual CONVOFF later, after an EXPORT/IMPORT was armed.
        ok = self._mqtt_publish_topic(topic, payload, retain=False, qos=0)
        text = f"{topic} = {payload}"
        self._gui_log(f"MQTT test send: {text} → {'ok' if ok else 'failed'}")
        return (True, text) if ok else (False, f"gửi thất bại: {text}")

    def set_mqtt_broker(self, host, port):
        """Validate, save and connect to a new broker address. Returns ``(ok, message)``.

        Refused while a process is starting, armed or running (same rule as the
        route editor), so a run never loses its broker mid-cycle.
        """
        if self.processes.busy():
            return False, "không đổi broker khi đang có quy trình chạy hoặc chờ"
        transport = self.mqtt_transport
        if not callable(getattr(transport, "reconfigure", None)):
            return False, "transport không hỗ trợ đổi broker"
        try:
            host, port = self.mqtt_broker_repository.save(host, port)
        except MqttBrokerConfigError as exc:
            return False, str(exc)
        except OSError as exc:
            return False, f"không lưu được địa chỉ broker: {exc}"
        self.mqtt_connected = False
        started = transport.reconfigure(host, port)
        self.mqtt = transport.client
        address = f"{host}:{port}"
        if started:
            self._gui_log(f"MQTT broker → {address} (đang kết nối)")
        else:
            self._gui_log(f"MQTT broker → {address}: không khởi động được ({transport.last_error})")
        self._emit_status(force=True)
        return True, address

    def _apply_saved_mqtt_broker(self, transport):
        """Before the first connect, use the saved broker address when it is valid."""
        if not callable(getattr(transport, "reconfigure", None)):
            return
        host, port = self.mqtt_broker_repository.load(transport.host, transport.port)
        if self.mqtt_broker_repository.last_error:
            self._log_warning(self.mqtt_broker_repository.last_error)
        transport.host, transport.port = host, port

    def _init_mqtt(self):
        transport = self.mqtt_transport
        self._apply_saved_mqtt_broker(transport)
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

            route = self.mqtt_flow_config
            if (topic == route.done_topic and not retained
                    and normalize_payload(raw) == normalize_payload(route.done_payload)):
                self.processes.on_belt_running()    # only ever stops a process, never starts one
            if topic == route.done_topic != route.trigger_topic:
                return
            if topic == route.trigger_topic:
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
            if self._camera_pick_client is not None:
                self._camera_pick_client.stop()
        except Exception:
            pass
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
