"""S5 regression tests: press-and-hold Cartesian jog (Kassow jog_linear, BASE).

Contract (same safety as the J2/J3 joint jog, plus the frame):
* no JogLinear velocity is published before SelectJoggingFrame(BASE) for
  *this* jog answered success; a rejection or no answer within the timeout
  cancels the jog;
* the dead-man, APP disable, zero-on-stop and the zero latch apply; once a
  Cartesian jog was used every stop also publishes a zero JogLinear;
* arbitration: a Cartesian jog is a jog owner (tasks, manual commands, the
  other jog kind and arming are refused while it is held, and it is refused
  while they own the robot);
* near a singularity the velocity is scaled down (MoveIt Servo band 17 -> 30)
  and at condition >= 30 the jog is refused / cancelled.

All publishers and service clients are fakes; nothing reaches a robot.
"""

import time
import unittest
from unittest import mock

import numpy as np

import kr810_gui.application.core as core_module
from kr810_gui.kinematics import load_kr810_chain
from kr810_gui.offline.sandbox import demo_task_kwargs
from tests.p1_fakes import GatedFuture, HarnessApp, completed_future, start_harness

HOME = [0.0, 0.0, 0.0, 90.0, 0.0, 90.0, 0.0]
CHAIN = load_kr810_chain()


class FrameClient:
    """SelectJoggingFrame fake: hands out the scripted futures in order."""

    def __init__(self):
        self.requests = []
        self.futures = []
        self.raise_error = None

    def call_async(self, request):
        if self.raise_error is not None:
            raise self.raise_error
        self.requests.append(request)
        return self.futures.pop(0) if self.futures else completed_future(True)


class Request:
    def __init__(self, ref=None):
        self.ref = ref


class LinearJogApp(HarnessApp):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.frame_client = FrameClient()
        self.jog_frame_client = self.frame_client
        self.jog_frame_request_factory = Request
        self.linear_messages = []
        self.linear_raise = None

    def _publish_jog_linear_velocities(self, vel):
        if self.linear_raise is not None:
            raise self.linear_raise
        self.linear_messages.append([float(v) for v in vel])


def band_pose(low, high):
    for t in np.linspace(1.0, 0.0, 400):
        q = np.radians(HOME) * t
        if low <= CHAIN.singularity(q).condition_number < high:
            return list(np.degrees(q))
    raise AssertionError("no pose in band")


class LinearJogCase(unittest.TestCase):
    def setUp(self):
        self.app = start_harness(self, LinearJogApp)
        self.app.feed_fresh_joints(HOME)
        self.frame = self.app.frame_client

    def tick(self, count=1):
        for _ in range(count):
            self.app.publish_jog()

    def nonzero_linear(self):
        return [m for m in self.app.linear_messages if any(m)]

    def start(self, axis=0, speed=20.0):
        return self.app.jog_linear(axis, speed)


class FrameConfirmation(LinearJogCase):
    def test_no_velocity_before_base_is_confirmed(self):
        pending = GatedFuture(True)
        self.frame.futures = [pending]
        self.assertTrue(self.start(0, 20.0))
        self.assertEqual([r.ref for r in self.frame.requests], [1], "BASE (ref=1) was not requested")
        self.tick(5)
        self.assertEqual(self.nonzero_linear(), [], "velocity published before the frame was confirmed")
        pending.complete(True)
        self.tick()
        self.assertEqual(self.nonzero_linear()[-1], [20.0, 0.0, 0.0])

    def test_rejected_frame_cancels_the_jog(self):
        self.frame.futures = [completed_future(False)]
        self.assertTrue(self.start(1, -15.0))
        self.tick(3)
        self.assertEqual(self.nonzero_linear(), [])
        self.assertIsNone(self.app.jog_linear_axis)
        self.assertEqual(self.app.linear_messages[-1], [0.0, 0.0, 0.0], "no zero JogLinear on cancel")
        self.assertIn("did not confirm the BASE", "\n".join(self.app.gui.logs))

    def test_no_frame_answer_times_out(self):
        self.frame.futures = [GatedFuture(True)]  # never answered
        with mock.patch.object(core_module, "JOG_FRAME_SELECT_TIMEOUT_SEC", 0.0):
            self.assertTrue(self.start())
        time.sleep(0.01)
        self.tick()
        self.assertIsNone(self.app.jog_linear_axis)
        self.assertEqual(self.nonzero_linear(), [])

    def test_frame_request_error_cancels(self):
        self.frame.raise_error = RuntimeError("service down")
        self.assertFalse(self.start())
        self.assertIsNone(self.app.jog_linear_axis)
        self.tick(2)
        self.assertEqual(self.nonzero_linear(), [])

    def test_base_is_requested_again_for_every_jog(self):
        for _ in range(2):
            self.assertTrue(self.start())
            self.tick(2)
            self.app.stop_jog()
        self.assertEqual([r.ref for r in self.frame.requests], [1, 1])

    def test_backend_without_cartesian_jog_rejects(self):
        self.app.jog_frame_client = None
        self.assertFalse(self.start())
        self.assertEqual(self.frame.requests, [])


class DeadmanAndStop(LinearJogCase):
    def test_stop_publishes_zero_on_both_topics(self):
        self.assertTrue(self.start(2, 10.0))
        self.tick(2)
        before = len(self.app.jog_publisher.messages())
        self.app.stop_jog()
        self.assertEqual(self.app.linear_messages[-1], [0.0, 0.0, 0.0])
        self.assertGreater(len(self.app.jog_publisher.messages()), before, "no zero JogJoint on stop")
        self.tick(3)
        self.assertEqual(self.app.linear_messages[-1], [0.0, 0.0, 0.0])

    def test_deadman_without_keepalive_cancels(self):
        self.assertTrue(self.start())
        self.tick()
        self.app._jog_keepalive_monotonic -= 1.0  # the GUI stopped refreshing
        self.tick()
        self.assertIsNone(self.app.jog_linear_axis)
        self.assertEqual(self.app.linear_messages[-1], [0.0, 0.0, 0.0])

    def test_keepalive_keeps_a_held_jog_alive(self):
        self.assertTrue(self.start())
        self.tick()
        self.assertTrue(self.app.jog_linear_keepalive(0))
        self.assertFalse(self.app.jog_linear_keepalive(1), "keep-alive for another axis accepted")

    def test_app_disable_cancels_on_the_next_tick(self):
        self.assertTrue(self.start())
        self.tick()
        self.app.app_enabled = False
        self.tick()
        self.assertIsNone(self.app.jog_linear_axis)
        self.assertEqual(self.app.linear_messages[-1], [0.0, 0.0, 0.0])

    def test_failed_zero_latches_and_blocks_new_jogs(self):
        self.assertTrue(self.start())
        self.tick()
        self.app.linear_raise = RuntimeError("publisher gone")
        self.app.stop_jog()
        self.assertTrue(self.app._jog_stop_pending)
        self.assertFalse(self.app.jog_joint(0, 10.0) or self.app.jog_joint_id is not None)
        self.assertFalse(self.start(), "Cartesian jog accepted while the stop is not published")
        self.app.linear_raise = None
        self.tick()  # the timer retries the zero
        self.assertFalse(self.app._jog_stop_pending)
        self.assertTrue(self.start(), "counterfactual: jog after the zero was published")

    def test_speed_is_clamped(self):
        self.assertTrue(self.start(0, 500.0))
        self.tick(2)
        self.assertEqual(self.nonzero_linear()[-1], [50.0, 0.0, 0.0])


class Arbitration(LinearJogCase):
    def test_cartesian_jog_owns_the_robot(self):
        self.assertTrue(self.start())
        self.tick()
        self.assertFalse(self.app.run_phase1_pick_place(**demo_task_kwargs()), "task started during a Cartesian jog")
        self.assertFalse(self.app.move_point(HOME, 10, "P1 manual"), "manual command during a Cartesian jog")
        self.app.jog_joint(0, 10.0)
        self.assertIsNone(self.app.jog_joint_id, "joint jog accepted during a Cartesian jog")
        self.app.stop_jog()
        self.assertTrue(self.start(), "counterfactual: jog again after release")

    def test_cartesian_jog_refused_while_a_joint_jog_is_held(self):
        self.app.jog_joint(0, 10.0)
        self.assertEqual(self.app.jog_joint_id, 0)
        self.assertFalse(self.start())
        self.app.stop_jog()
        self.assertTrue(self.start())

    def test_cartesian_jog_refused_while_a_manual_command_owns_the_robot(self):
        self.app.fake_kord.hold = True
        self.assertTrue(self.app.move_point(HOME, 10, "P1 manual owner"))
        self.assertTrue(self.app.fake_kord.wait_until_parked(1))
        self.assertFalse(self.start())
        self.app.fake_kord.is_live = False
        self.app.fake_kord.release_all()
        self.assertEqual(self.app.watcher.join("P1 manual owner"), [])

    def test_cartesian_jog_refused_while_export_is_armed(self):
        self.app.fake_transport.callbacks["on_connect"](0)
        self.assertTrue(self.app.start_mqtt_pick_place_process("export", **demo_task_kwargs()))
        self.assertFalse(self.start())


class SingularityHandling(LinearJogCase):
    def test_singular_pose_refuses_the_jog(self):
        self.app.feed_fresh_joints([0.0] * 7)
        self.assertFalse(self.start())
        self.assertEqual(self.frame.requests, [], "frame requested for a refused jog")

    def test_near_singular_pose_scales_the_velocity(self):
        q = band_pose(23.0, 24.0)  # scale ~ (30 - 23.5) / 13 ~ 0.5
        self.app.feed_fresh_joints(q)
        self.assertTrue(self.start(0, 20.0))
        self.tick(2)
        velocity = self.nonzero_linear()[-1][0]
        self.assertGreater(velocity, 0.0)
        self.assertLess(velocity, 12.0, "velocity not reduced near the singularity")

    def test_reaching_a_singularity_while_jogging_cancels(self):
        self.assertTrue(self.start())
        self.tick()
        self.app.feed_fresh_joints([0.0] * 7)  # the arm straightened while jogging
        self.assertFalse(self.app.jog_linear_keepalive(0))
        self.assertIsNone(self.app.jog_linear_axis)
        self.assertEqual(self.app.linear_messages[-1], [0.0, 0.0, 0.0])
        self.assertIn("singular", "\n".join(self.app.gui.logs))


class JointJogUnchanged(LinearJogCase):
    def test_joint_only_session_publishes_no_jog_linear(self):
        self.app.jog_joint(0, 10.0)
        self.tick(2)
        self.app.stop_jog()
        self.assertEqual(self.app.linear_messages, [], "a joint-only session touched the JogLinear topic")


if __name__ == "__main__":
    unittest.main()
