"""Offline backend: the production application core on a simulated cell.

``OfflineBackend`` is a :class:`~kr810_gui.application.core.RobotApplication`
bound to :mod:`kr810_gui.offline.robot_sim` instead of ROS 2 / KORD /
Paho. Every application decision (gates, preflight, PickPlaceTask sequence,
physical-arrival checks, MQTT workflow, state machine) is the same code that
runs on the real robot.

Safety properties:

* no ROS, KORD, network socket or broker is used - MQTT is an in-memory
  loopback broker;
* runtime data (taught points, MQTT route, telemetry) is redirected to a
  sandbox directory by :func:`configure_sandbox`; the real
  ``~/.config/kr810_control`` files are never read or written.
"""

import os
import tempfile
import threading
import time
from types import SimpleNamespace

from .sandbox import DEMO_POINTS, configure_sandbox, demo_task_kwargs  # noqa: F401
from ..application.core import RobotApplication
from ..settings.motion import HOME_JOINTS_DEG
from ..telemetry import CycleRecorder, NullRecorder
from .robot_sim import (
    LoopbackBroker,
    SimulatedCell,
    SimulatedGripperClient,
    SimulatedJogFrameClient,
    SimulatedKord,
    SimulatedMotionAdapter,
    SimulatedRobot,
)


class OfflineBackend(RobotApplication):
    backend_name = "OFFLINE SIMULATION"

    def __init__(
        self,
        *,
        time_scale=1.0,
        auto_trigger_delay_sec=None,
        joint_noise_deg=0.005,
        tcp_noise_mm=0.02,
        mqtt_flow_repository=None,
        telemetry_dir=None,
        seed=None,
        camera_pick_enabled=None,
        camera_pick_calibration_path=None,
        camera_pick_measure=None,
        camera_pick_worker_factory=None,
        camera_pick_speeds_path=None,
        process_dir=None,
    ):
        self.broker = LoopbackBroker()
        self.robot = SimulatedRobot(
            home_joints=HOME_JOINTS_DEG,
            time_scale=time_scale,
            joint_noise_deg=joint_noise_deg,
            tcp_noise_mm=tcp_noise_mm,
            seed=seed,
        )
        self.sim_kord = SimulatedKord(self.robot, on_sample=self._on_kord_sample)
        self._init_application(
            kord=self.sim_kord,
            ros_motion=SimulatedMotionAdapter(self.robot),
            gripper_client=SimulatedGripperClient(self.robot),
            gripper_request_factory=SimpleNamespace,
            jog_frame_client=SimulatedJogFrameClient(self.robot),
            jog_frame_request_factory=SimpleNamespace,
            mqtt_transport=self.broker.client("kr810_app"),
            mqtt_flow_repository=mqtt_flow_repository,
            telemetry=self._offline_telemetry(telemetry_dir),
            camera_pick_enabled=camera_pick_enabled,
            camera_pick_calibration_path=camera_pick_calibration_path,
            camera_pick_measure=camera_pick_measure,
            camera_pick_worker_factory=camera_pick_worker_factory,
            camera_pick_speeds_path=camera_pick_speeds_path,
            process_dir=self._offline_process_dir(process_dir),
        )
        self.time_scale = max(0.01, float(time_scale))
        if self.time_scale != 1.0:
            # Simulated time also compresses the gripper pulse/settle timing.
            scale = self.time_scale
            self.gripper_controller.sleep = lambda seconds: time.sleep(seconds / scale)
            self.gripper_controller.monotonic = lambda: time.monotonic() * scale
        self.robot.on_state = self._ingest_system_state
        self.robot.start()
        self.sim_kord.ensure_started()

        self._jog_stop = threading.Event()
        self._jog_thread = threading.Thread(target=self._jog_loop, daemon=True, name="sim-jog-timer")
        self._jog_thread.start()

        self.cell = SimulatedCell(
            self.broker,
            self,
            trigger_delay_sec=auto_trigger_delay_sec or 0.0,
            auto=auto_trigger_delay_sec is not None,
        )
        self.cell.start()
        self._register_pose_dict(DEMO_POINTS)
        self._register_camera_pick_pose()

    def _register_camera_pick_pose(self):
        """MoveJoint to the calibrated capture joints lands on its pendant TCP/RPY in the simulator."""
        cal, _ = self._camera_pick_calibration()
        if cal is not None:
            self.robot.register_pose(list(cal.capture_joints), cal.capture_tcp.tolist(), cal.capture_rpy.tolist())

    def _offline_process_dir(self, process_dir):
        # Never the operator's real lists: an explicit folder, the sandbox, or a throw-away one.
        directory = process_dir or os.environ.get("KR810_PROCESS_DIR")
        if not directory:
            self._temporary_process_dir = tempfile.TemporaryDirectory(prefix="kr810_offline_")
            directory = self._temporary_process_dir.name
        return directory

    @staticmethod
    def _offline_telemetry(telemetry_dir):
        # Offline cycles are recorded only into an explicit or sandboxed
        # directory, never into the real measurement directory by accident.
        directory = telemetry_dir or os.environ.get("KR810_TELEMETRY_SANDBOX_DIR")
        if not directory:
            return NullRecorder()
        return CycleRecorder(directory)

    # ------------------------------------------------------------------
    def _jog_loop(self):
        # Same 100 Hz publication period as the ROS timer.
        while not self._jog_stop.wait(0.01):
            self.publish_jog()

    def _publish_jog_velocities(self, jsvel):
        self.robot.set_jog(jsvel)

    def _publish_jog_linear_velocities(self, vel):
        self.robot.set_jog_linear(vel)

    def _register_pose_dict(self, points):
        for joints_key, tcp_key in (
            ("point_a", "point_a_tcp"),
            ("point_a_prime", "point_a_prime_tcp"),
            ("point_b", "point_b_tcp"),
            ("point_b_prime", "point_b_prime_tcp"),
        ):
            joints, tcp = points.get(joints_key), points.get(tcp_key)
            if joints and isinstance(tcp, dict) and len(joints) == 7:
                self.robot.register_pose(joints, tcp["pos"], tcp["rot"])

    def run_phase1_pick_place(self, point_a, point_b, speed, **kwargs):
        # Teach the simulated kinematics the operator's poses so MoveLinear
        # to a station also moves the joints (no IK in the simulation).
        self._register_pose_dict(
            {
                "point_a": point_a,
                "point_b": point_b,
                "point_a_prime": kwargs.get("point_a_prime"),
                "point_b_prime": kwargs.get("point_b_prime"),
                "point_a_tcp": kwargs.get("point_a_tcp"),
                "point_b_tcp": kwargs.get("point_b_tcp"),
                "point_a_prime_tcp": kwargs.get("point_a_prime_tcp"),
                "point_b_prime_tcp": kwargs.get("point_b_prime_tcp"),
            }
        )
        return super().run_phase1_pick_place(point_a, point_b, speed, **kwargs)

    def set_mqtt_broker(self, host, port):
        """The offline backend always uses its in-memory broker."""
        return False, "chế độ offline dùng broker nội bộ"

    def simulate_trigger(self, retained=False):
        """Publish the configured trigger as the simulated ESP32 would."""
        return self.cell.trigger(retained=retained)

    def shutdown(self):
        super().shutdown()
        self._jog_stop.set()
        self.cell.stop()
        self.robot.stop()
