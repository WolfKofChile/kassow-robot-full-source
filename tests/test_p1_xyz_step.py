"""S3/S4 regression tests: XYZ step pre-send checks and the joint-space step.

S3 (MoveLinear, the controller does the IK) - before a request is sent:
* the controller TCP the target is built from is at most 0.5 s old;
* the robot is settled (fresh joint feedback, not moving);
* the nominal-model singularity guard passes along the straight line
  (refused at condition >= 30, speed capped at 10 mm/s from 17);
* consecutive steps keep the last *commanded* orientation instead of
  re-commanding a drifting measured roll/pitch/yaw.

S4 (``mode="joint"``: app IK -> existing MoveJoint) - additionally:
* unavailable until a validated tool offset is configured;
* live direct KORD, and the model TCP at the current joints within 1 mm of
  the controller TCP;
* after KORD-confirmed arrival the controller TCP must be within 2 mm of the
  intended target, otherwise the mode is disabled for the session.

The fake robot is cooperative and kinematically consistent: a submitted
request moves its joints/TCP instantly through the public feedback callbacks.
No ROS, KORD helper, broker, robot or runtime file is used.
"""

import math
import time
import unittest
from types import SimpleNamespace

import numpy as np

from kr810_gui.kinematics import load_kr810_chain, solve_ik
from tests.p1_fakes import HarnessApp, start_harness

HOME = [0.0, 0.0, 0.0, 90.0, 0.0, 90.0, 0.0]
TOOL = (0.0, 0.0, 182.5)
CHAIN = load_kr810_chain()


def rpy_from_matrix(R):
    b = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    return [math.degrees(math.atan2(R[2, 1], R[2, 2])), math.degrees(b), math.degrees(math.atan2(R[1, 0], R[0, 0]))]


def model_tcp(joints_deg, tool=TOOL):
    T = CHAIN.forward(np.radians(joints_deg))
    return list(T[:3, 3] * 1000.0 + T[:3, :3] @ np.asarray(tool)), rpy_from_matrix(T[:3, :3])


class FakeRobotApp(HarnessApp):
    """Harness app plus a cooperative, model-consistent fake robot."""

    def __init__(self, **kwargs):
        self.tcp_error_after_move = np.zeros(3)  # S4 arrival-check injection
        self.streaming = False  # re-publish the current SystemState on every controller sleep
        super().__init__(on_move_joint=self._on_move_joint, **kwargs)
        self.fake_motion.move_linear_client.on_call = self._on_move_linear
        clock_sleep = self.motion_controller.sleep

        def sleep(seconds):
            clock_sleep(seconds)
            if self.streaming:  # like the real controller's continuous /kr/system/state
                self.put(self.joints_now, self.pos_now, self.rot_now)

        self.motion_controller.sleep = sleep

    def put(self, joints, pos=None, rot=None):
        """Robot at ``joints``; TCP from the model (+ TOOL) unless given."""
        model_pos, model_rot = model_tcp(joints)
        self.joints_now = [float(v) for v in joints]
        self.pos_now = list(pos if pos is not None else model_pos)
        self.rot_now = list(rot if rot is not None else model_rot)
        self.feed_fresh_joints(self.joints_now)
        self.state_callback(SimpleNamespace(
            sensed_pos=self.joints_now,
            pos=list(self.pos_now),
            rot=list(self.rot_now),
            robot_state=SimpleNamespace(str="STANDBY"),
            robot_mode=SimpleNamespace(str="AUTONOMOUS"),
        ))

    def _on_move_linear(self, request):
        # The controller reaches the commanded TCP; joints are not modelled here.
        self.pos_now, self.rot_now = list(request.pos), list(request.rot)
        self.feed_fresh_joints(self.joints_now)
        self.state_callback(SimpleNamespace(
            sensed_pos=self.joints_now, pos=list(request.pos), rot=list(request.rot),
            robot_state=SimpleNamespace(str="STANDBY"), robot_mode=SimpleNamespace(str="AUTONOMOUS"),
        ))

    def _on_move_joint(self, request):
        target = [float(v) for v in request.jsconf]
        pos, rot = model_tcp(target)
        self.put(target, list(np.asarray(pos) + self.tcp_error_after_move), rot)


class XyzCase(unittest.TestCase):
    def setUp(self):
        self.app = start_harness(self, FakeRobotApp)
        self.linear = self.app.fake_motion.move_linear_client
        self.joint = self.app.fake_motion.move_joint_client
        self.app.put(HOME)

    def step(self, delta=(0.0, 0.0, 5.0), speed=20.0, **kwargs):
        self.assertTrue(self.app.cartesian_step(*delta, speed_mm_s=speed, **kwargs), "harness: step not accepted")
        alive = self.app.watcher.join("cartesian-step-worker")
        self.assertEqual(alive, [], "XYZ worker did not finish")

    def last_log(self):
        return self.app.gui.logs[-1] if self.app.gui.logs else ""


class S3_LinearStepChecks(XyzCase):
    def test_control_step_from_home_sends_the_translated_target(self):
        start_pos, start_rot = model_tcp(HOME)
        self.step((0.0, 0.0, 5.0))
        self.assertEqual(self.linear.count(), 1, self.last_log())
        request = self.linear.requests[0]
        np.testing.assert_allclose(request.pos, np.asarray(start_pos) + [0.0, 0.0, 5.0], atol=1e-9)
        np.testing.assert_allclose(request.rot, start_rot, atol=1e-9)
        self.assertEqual(request.tvalue, 20.0)
        self.assertTrue(self.last_log().startswith("✓"), self.last_log())

    def test_stale_controller_tcp_is_refused(self):
        self.app._last_system_state_monotonic = time.monotonic() - 1.0  # 1 s old pose
        self.step()
        self.assertEqual(self.linear.count(), 0)
        self.assertIn("old", self.last_log())

    def test_unsettled_robot_is_refused(self):
        self.app._last_state_monotonic = 0.0  # no fresh joint feedback
        self.app._last_kord_joint_monotonic = 0.0
        self.step()
        self.assertEqual(self.linear.count(), 0)
        self.assertIn("not settled", self.last_log())

    def test_singular_start_is_refused_before_sending(self):
        self.app.put([0.0] * 7)  # stretched arm: Jacobian rank-deficient
        self.step((0.0, 0.0, -5.0))
        self.assertEqual(self.linear.count(), 0)
        self.assertIn("singularity guard", self.last_log())

    def test_near_singular_start_caps_the_speed(self):
        q = None
        for t in np.linspace(1.0, 0.0, 400):
            if 19.0 <= CHAIN.singularity(np.radians(HOME) * t).condition_number < 24.0:
                q = list(np.array(HOME) * t)
                break
        self.app.put(q)
        self.step((1.0, 0.0, 0.0), speed=50.0)
        self.assertEqual(self.linear.count(), 1, self.last_log())
        self.assertEqual(self.linear.requests[0].tvalue, 10.0)
        self.assertTrue(any("speed limited" in line for line in self.app.gui.logs))

    def test_missing_model_fails_closed(self):
        self.app._kinematics, self.app._kinematics_error = None, "FileNotFoundError: model"
        self.step()
        self.assertEqual(self.linear.count(), 0)
        self.assertIn("kinematics model unavailable", self.last_log())

    def test_consecutive_steps_hold_the_commanded_orientation(self):
        self.step((0.0, 0.0, 5.0))
        commanded = list(self.linear.requests[0].rot)
        pos = list(self.linear.requests[0].pos)
        drifted = [commanded[0] + 0.4, commanded[1] - 0.3, commanded[2] + 0.2]  # measured RPY noise
        self.app.put(self.app.joints_now, pos, drifted)
        self.step((0.0, 0.0, 5.0))
        np.testing.assert_allclose(self.linear.requests[1].rot, commanded, atol=1e-9)

    def test_moved_robot_uses_the_measured_orientation_again(self):
        self.step((0.0, 0.0, 5.0))
        elsewhere_pos = list(np.asarray(self.linear.requests[0].pos) + [30.0, 0.0, 0.0])
        new_rot = [v + 3.0 for v in self.linear.requests[0].rot]
        self.app.put(self.app.joints_now, elsewhere_pos, new_rot)  # e.g. moved with the pendant
        self.step((0.0, 0.0, 5.0))
        np.testing.assert_allclose(self.linear.requests[1].rot, new_rot, atol=1e-9)


class S4_JointStep(XyzCase):
    def setUp(self):
        super().setUp()
        self.app.streaming = True
    def joint_step(self, delta=(0.0, 0.0, 5.0)):
        self.step(delta, mode="joint", joint_speed_deg_s=25.0)

    def test_unavailable_without_a_validated_tool_offset(self):
        self.app.tool_offset_mm = None
        self.joint_step()
        self.assertEqual(self.joint.count() + self.linear.count(), 0)
        self.assertIn("tool offset from a passing S2", self.last_log())

    def test_control_step_moves_joints_to_the_ik_target(self):
        self.app.tool_offset_mm = TOOL
        start_pos, _ = model_tcp(HOME)
        self.joint_step((0.0, 0.0, 5.0))
        self.assertEqual(self.joint.count(), 1, self.last_log())
        self.assertEqual(self.linear.count(), 0)
        request = self.joint.requests[0]
        reached, _ = model_tcp(request.jsconf)
        np.testing.assert_allclose(reached, np.asarray(start_pos) + [0.0, 0.0, 5.0], atol=0.05)
        self.assertEqual(request.tvalue, 10.0, "joint-step speed must be capped at 10 deg/s")
        self.assertTrue(self.last_log().startswith("✓"), self.last_log())

    def test_no_fresh_state_after_arrival_is_not_a_success(self):
        self.app.tool_offset_mm = TOOL
        self.app.streaming = False  # the controller TCP stops updating
        self.joint_step()
        self.assertEqual(self.joint.count(), 1)
        self.assertIn("no fresh controller TCP", self.last_log())

    def test_model_mismatch_at_the_current_pose_is_refused(self):
        self.app.tool_offset_mm = TOOL
        pos, rot = model_tcp(HOME)
        self.app.put(HOME, list(np.asarray(pos) + [0.0, 3.0, 0.0]), rot)  # controller 3 mm elsewhere
        self.joint_step()
        self.assertEqual(self.joint.count(), 0)
        self.assertIn("disagree", self.last_log())

    def test_kord_not_live_is_refused(self):
        self.app.tool_offset_mm = TOOL
        self.app.fake_kord.is_live = False
        self.joint_step()
        self.assertEqual(self.joint.count(), 0)
        self.assertIn("needs live direct KORD", self.last_log())  # refused before IK, not by MoveJoint

    def test_missed_target_disables_the_mode(self):
        self.app.tool_offset_mm = TOOL
        self.app.tcp_error_after_move = np.array([0.0, 0.0, 4.0])  # the real TCP lands 4 mm off
        self.joint_step()
        self.assertEqual(self.joint.count(), 1)
        self.assertIn("disabled", self.last_log())
        self.app.tcp_error_after_move = np.zeros(3)
        self.app.put(self.app.joints_now)
        self.joint_step()
        self.assertEqual(self.joint.count(), 1, "a disabled joint-space mode sent another MoveJoint")
        self.assertFalse(self.app.joint_step_availability()[0])

    def test_joint_step_is_refused_near_a_singularity(self):
        self.app.tool_offset_mm = TOOL
        q = None
        for t in np.linspace(1.0, 0.0, 400):
            if 18.0 <= CHAIN.singularity(np.radians(HOME) * t).condition_number < 25.0:
                q = list(np.array(HOME) * t)
                break
        self.app.put(q)
        self.joint_step((1.0, 0.0, 0.0))
        self.assertEqual(self.joint.count(), 0)
        self.assertIn("singular", self.last_log())


class XyzStatusTests(XyzCase):
    def test_status_reports_the_command_owner_for_the_ui(self):
        self.assertIsNone(self.app._status_dict()["command_owner"])
        self.app.fake_kord.hold = True  # park a manual MoveJoint before its motion
        self.assertTrue(self.app.move_point(HOME, 10, "P1 owner probe"))
        self.assertTrue(self.app.fake_kord.wait_until_parked(1))
        self.assertEqual(self.app._status_dict()["command_owner"], "manual")
        self.app.fake_kord.is_live = False
        self.app.fake_kord.release_all()
        self.assertEqual(self.app.watcher.join("P1 owner probe"), [])


if __name__ == "__main__":
    unittest.main()
