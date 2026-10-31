"""Roadmap phase 1 safety gates (software level, offline).

* MoveJoint arrival requires direct KORD to be live during the whole wait.
* Jog dead-man: jog stops without GUI keep-alive.
* Automated cycles start only near HOME or the source approach pose.

These verify software behaviour only. Physical validation follows
docs/EXPERIMENT_PLAN.md (operator-run tests T1-T3).
"""

import tempfile
import threading
import time
import unittest
from pathlib import Path

from kr810_gui.offline.backend import OfflineBackend
from kr810_gui.offline.sandbox import demo_task_kwargs
from kr810_gui.robot.motion import MotionController
from kr810_gui.runtime.mqtt_flow_config import MqttFlowConfigRepository
from kr810_gui.settings.motion import (
    HOME_JOINTS_DEG,
    JOG_DEADMAN_SEC,
    KORD_ARRIVAL_MAX_AGE_SEC,
    KORD_LOSS_TIMEOUT_SEC,
    START_POSE_TOLERANCE_DEG,
)
from kr810_gui.tasks.pick_place import check_start_pose
from tests.test_offline_backend import FakeGui, wait_until
from tests.test_robot_controllers import Clock, Future, MotionAdapter


class ScheduledKord:
    """KORD fake whose liveness follows a schedule of (until_time, live)."""

    last_error = ""

    def __init__(self, clock, schedule):
        self.clock = clock
        self.schedule = schedule
        self.ages = []

    def wait_for_feedback(self, timeout_sec):
        return True

    def live(self, max_age_sec=0.75):
        self.ages.append(max_age_sec)
        for until, value in self.schedule:
            if self.clock.now < until:
                return value
        return self.schedule[-1][1]


def controller(clock, kord, future):
    return MotionController(
        ros_motion=MotionAdapter(future),
        kord=kord,
        enabled=lambda: True,
        aborted=lambda: False,
        state_fresh=lambda: True,
        joint_state_fresh=lambda: True,  # ROS fallback keeps "fresh" joints
        get_joints=lambda: [0.0] * 7,     # already at target
        get_tcp_pose=lambda: None,
        motion_lock=threading.Lock(),
        monotonic=clock.monotonic,
        sleep=clock.sleep,
    )


class KordArrivalGateTests(unittest.TestCase):
    def test_lost_kord_cannot_confirm_arrival_even_with_fresh_ros_joints(self):
        clock = Clock(step=0.05)
        # live for the pre-checks, then lost for the rest of the move
        kord = ScheduledKord(clock, [(clock.now + 0.001, True), (float("inf"), False)])
        ok, reason = controller(clock, kord, Future(done_after=3)).move_joint([0.0] * 7, 10)
        self.assertFalse(ok)
        self.assertIn("direct KORD feedback lost during MoveJoint", reason)
        self.assertIn(KORD_ARRIVAL_MAX_AGE_SEC, kord.ages)
        self.assertLess(clock.now - 10.0, KORD_LOSS_TIMEOUT_SEC + 1.0)

    def test_short_dropout_then_recovery_still_arrives(self):
        clock = Clock(step=0.05)
        start = clock.now
        kord = ScheduledKord(
            clock, [(start + 0.001, True), (start + 0.5, False), (float("inf"), True)]
        )
        ok, reason = controller(clock, kord, Future(done_after=2)).move_joint([0.0] * 7, 10)
        self.assertEqual((ok, reason), (True, "arrived"))
        self.assertGreaterEqual(clock.now - start, 0.5)


class StartPoseTests(unittest.TestCase):
    def test_pure_check(self):
        home = [0, 0, 0, 90, 0, 90, 0]
        ok, nearest, error = check_start_pose([0.5, 0, 0, 90, 0, 90, 0], {"HOME": home}, 3.0)
        self.assertEqual((ok, nearest), (True, "HOME"))
        self.assertAlmostEqual(error, 0.5)
        ok, nearest, error = check_start_pose([10, 0, 0, 90, 0, 90, 0], {"HOME": home, "A'": [10] * 7}, 3.0)
        self.assertFalse(ok)
        self.assertEqual(nearest, "HOME")
        self.assertAlmostEqual(error, 10.0)
        self.assertFalse(check_start_pose([0] * 6, {"HOME": home}, 3.0)[0])


class OfflineGateTests(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.backend = OfflineBackend(
            time_scale=50.0,
            joint_noise_deg=0.0,
            tcp_noise_mm=0.0,
            mqtt_flow_repository=MqttFlowConfigRepository(Path(self._tmp.name) / "route.json"),
        )
        self.gui = FakeGui()
        self.backend.set_gui(self.gui)
        self.assertTrue(wait_until(self.backend.kord_feedback_live, 5.0))
        self.backend.set_app_enabled(True)

    def tearDown(self):
        self.backend.shutdown()
        self._tmp.cleanup()

    def joints(self):
        return self.backend.robot.snapshot()[0]

    def test_jog_stops_without_keepalive(self):
        self.backend.robot.time_scale = 1.0
        self.backend.jog_joint(0, 10.0)
        time.sleep(JOG_DEADMAN_SEC + 0.3)
        self.assertIsNone(self.backend.jog_joint_id)
        self.assertIn("dead-man", self.gui.text())
        moved = self.joints()[0]
        time.sleep(0.3)
        self.assertAlmostEqual(self.joints()[0], moved, places=6)
        self.assertLess(abs(moved), 10.0 * (JOG_DEADMAN_SEC + 0.15))

    def test_jog_continues_with_keepalive(self):
        self.backend.robot.time_scale = 1.0
        self.backend.jog_joint(1, 10.0)
        for _ in range(8):
            time.sleep(0.1)
            self.assertTrue(self.backend.jog_keepalive(1))
        self.assertEqual(self.backend.jog_joint_id, 1)
        self.assertGreater(self.joints()[1], 5.0)
        self.backend.stop_jog()
        self.assertFalse(self.backend.jog_keepalive(1))

    def test_cycle_rejected_away_from_start_pose(self):
        self.backend.robot.time_scale = 1.0
        self.backend.jog_joint(0, 30.0)
        while abs(self.joints()[0]) < START_POSE_TOLERANCE_DEG + 2.0:
            self.backend.jog_keepalive(0)
            time.sleep(0.02)
        self.backend.stop_jog()
        time.sleep(0.1)
        self.assertFalse(self.backend.run_phase1_pick_place(**demo_task_kwargs()))
        self.assertFalse(self.backend.start_mqtt_pick_place_process("export", **demo_task_kwargs()))
        self.assertIn("not at a known start pose", self.gui.text())
        self.assertEqual([m for m in self.backend.robot.motion_log], [])
        ok, message = self.backend.check_start_pose("A_TO_B", demo_task_kwargs()["point_a_prime"])
        self.assertFalse(ok)
        self.assertIn("HOME", message)

    def test_cycle_allowed_from_source_approach(self):
        self.backend.robot.time_scale = 50.0
        self.assertTrue(self.backend.move_point(demo_task_kwargs()["point_b_prime"], 30, "to B'"))
        self.assertTrue(wait_until(lambda: not self.backend.motion_busy and not self.backend.robot.busy(), 10))
        time.sleep(0.1)
        ok, _ = self.backend.check_start_pose("B_TO_A", demo_task_kwargs()["point_b_prime"])
        self.assertTrue(ok)
        self.assertFalse(self.backend.check_start_pose("A_TO_B", demo_task_kwargs()["point_a_prime"])[0])
        self.assertTrue(self.backend.run_phase1_pick_place(**demo_task_kwargs(), direction="B_TO_A"))
        self.assertTrue(wait_until(lambda: not self.backend._task_thread_active(), 30))
        self.assertEqual(self.backend._process_snapshot()["process_state"], "DONE")
        self.assertEqual(self.joints(), [float(v) for v in HOME_JOINTS_DEG])

    def test_kord_loss_mid_cycle_stops_cycle_without_completion(self):
        self.backend.robot.time_scale = 1.0
        self.assertTrue(self.backend.start_mqtt_pick_place_process("export", **demo_task_kwargs()))
        self.backend.simulate_trigger()
        self.assertTrue(wait_until(lambda: self.backend.robot.busy(), 5.0))
        self.backend.sim_kord.dropout = True
        self.assertTrue(wait_until(lambda: not self.backend._task_thread_active(), 30.0))
        snapshot = self.backend._process_snapshot()
        self.assertEqual(snapshot["process_state"], "ERROR")
        self.assertIn("KORD feedback lost", snapshot["process_error"])
        self.assertEqual(len(self.backend.robot.motion_log), 1)
        self.assertEqual([m[3] for m in self.backend.broker.messages("MASTER")], [b"CONVOFF"])


if __name__ == "__main__":
    unittest.main()
