import threading
import unittest

from kr810_gui.robot.gripper import GripperController
from kr810_gui.robot.motion import MotionController


class Clock:
    def __init__(self, step=0.05):
        self.now = 10.0
        self.step = step
        self.sleeps = []

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.sleeps.append(seconds)
        self.now += max(float(seconds), self.step)


class Result:
    success = True


class Future:
    def __init__(self, done_after=1):
        self.done_after = done_after
        self.calls = 0

    def done(self):
        self.calls += 1
        return self.calls >= self.done_after

    def result(self):
        return Result()


class Client:
    def __init__(self, future=None):
        self.future = future or Future()
        self.requests = []

    def wait_for_service(self, timeout_sec):
        return True

    def call_async(self, request):
        self.requests.append(request)
        return self.future


class Request:
    pass


class MotionAdapter:
    def __init__(self, future=None):
        self.move_joint_client = Client(future)
        self.move_linear_client = Client(future)

    def move_joint_request(self, target, speed):
        request = Request()
        request.jsconf = [float(value) for value in target]
        request.ttype = 0
        request.tvalue = float(speed)
        return request

    def move_linear_request(self, position, orientation, speed):
        request = Request()
        request.pos = [float(value) for value in position]
        request.rot = [float(value) for value in orientation]
        request.ref = 1
        request.ttype = 0
        request.tvalue = float(speed)
        return request


class Kord:
    def __init__(self, available=True):
        self.available = available
        self.last_error = "unavailable"

    def wait_for_feedback(self, timeout_sec):
        return self.available

    def live(self):
        return self.available


def motion_controller(*, joints, fresh=True, future=None, kord=None, clock=None):
    clock = clock or Clock()
    adapter = MotionAdapter(future)
    controller = MotionController(
        ros_motion=adapter,
        kord=kord or Kord(),
        enabled=lambda: True,
        aborted=lambda: False,
        state_fresh=lambda: fresh,
        joint_state_fresh=lambda: fresh,
        get_joints=lambda: list(joints),
        get_tcp_pose=lambda: {"pos": [0.0, 0.0, 0.0], "rot": [0.0, 0.0, 0.0]},
        motion_lock=threading.Lock(),
        monotonic=clock.monotonic,
        sleep=clock.sleep,
    )
    return controller, adapter


class MotionControllerTests(unittest.TestCase):
    def test_move_joint_requires_direct_kord_before_ros_request(self):
        controller, adapter = motion_controller(joints=[0] * 7, kord=Kord(False))
        ok, reason = controller.move_joint([0] * 7, 10)
        self.assertFalse(ok)
        self.assertIn("direct KORD", reason)
        self.assertEqual(adapter.move_joint_client.requests, [])

    def test_move_joint_requires_seven_joints(self):
        controller, adapter = motion_controller(joints=[0] * 7)
        self.assertEqual(controller.move_joint([0] * 6, 10), (False, "target must contain 7 joints"))
        self.assertEqual(adapter.move_joint_client.requests, [])

    def test_service_success_alone_does_not_complete_motion(self):
        clock = Clock(step=200.0)
        controller, _adapter = motion_controller(joints=[50] * 7, clock=clock)
        ok, reason = controller.move_joint([0] * 7, 10)
        self.assertFalse(ok)
        self.assertIn("hard watchdog", reason)

    def test_physical_arrival_completes_only_after_service_handling(self):
        future = Future(done_after=8)
        controller, adapter = motion_controller(joints=[0] * 7, future=future)
        self.assertEqual(controller.move_joint([0] * 7, 10), (True, "arrived"))
        request = adapter.move_joint_client.requests[0]
        self.assertEqual(request.jsconf, [0.0] * 7)
        self.assertEqual((request.ttype, request.tvalue), (0, 10.0))
        self.assertGreaterEqual(future.calls, 8)

    def test_move_joint_speed_reaches_request_and_clamps_above_thirty(self):
        controller, adapter = motion_controller(joints=[0] * 7)
        self.assertEqual(controller.move_joint([0] * 7, 30), (True, "arrived"))
        self.assertEqual(adapter.move_joint_client.requests[0].tvalue, 30.0)

        controller, adapter = motion_controller(joints=[0] * 7)
        self.assertEqual(controller.move_joint([0] * 7, 45), (True, "arrived"))
        self.assertEqual(adapter.move_joint_client.requests[0].tvalue, 30.0)

    def test_stale_feedback_cannot_complete_motion(self):
        clock = Clock(step=200.0)
        controller, _adapter = motion_controller(joints=[0] * 7, fresh=False, clock=clock)
        ok, reason = controller.move_joint([0] * 7, 10)
        self.assertFalse(ok)
        self.assertIn("hard watchdog", reason)

    def test_move_linear_preserves_xyz_rpy_frame_and_tt_vel(self):
        controller, adapter = motion_controller(joints=[0] * 7)
        controller.get_tcp_pose = lambda: {
            "pos": [100.0, 200.0, 300.0],
            "rot": [180.0, 0.0, 90.0],
        }
        ok, reason = controller.move_linear(
            [100, 200, 300], [180, 0, 90], 20, no_progress_timeout_sec=30
        )
        self.assertEqual((ok, reason), (True, "arrived"))
        request = adapter.move_linear_client.requests[0]
        self.assertEqual(request.pos, [100.0, 200.0, 300.0])
        self.assertEqual(request.rot, [180.0, 0.0, 90.0])
        self.assertEqual((request.ref, request.ttype, request.tvalue), (1, 0, 20.0))

    def test_existing_watchdog_constants_remain_in_controller(self):
        import inspect
        source = inspect.getsource(MotionController)
        self.assertIn("MOVE_SERVICE_HARD_TIMEOUT_SEC", source)
        self.assertIn("PHASE1_LINEAR_PROGRESS_POS_EPS_MM", source)
        self.assertIn("PHASE1_LINEAR_PROGRESS_ROT_EPS_DEG", source)

    def test_linear_no_progress_watchdog_behavior_is_preserved(self):
        clock = Clock(step=10.0)
        controller, _adapter = motion_controller(joints=[0] * 7, clock=clock)
        controller.get_tcp_pose = lambda: {
            "pos": [100.0, 100.0, 100.0],
            "rot": [0.0, 0.0, 0.0],
        }
        ok, reason = controller.move_linear(
            [0, 0, 0], [0, 0, 0], 20, no_progress_timeout_sec=30
        )
        self.assertFalse(ok)
        self.assertIn("no Cartesian pose progress for 30s", reason)


class GripperControllerTests(unittest.TestCase):
    def make_controller(self, *, feedback=True):
        clock = Clock()
        client = Client()
        controller = GripperController(
            client=client,
            request_factory=Request,
            enabled=lambda: True,
            aborted=lambda: False,
            gripper_lock=threading.Lock(),
            feedback_checker=(lambda action: True) if feedback else None,
            monotonic=clock.monotonic,
            sleep=clock.sleep,
        )
        return controller, client, clock

    def test_grip_and_release_use_existing_outputs_and_pulse(self):
        grip, grip_client, grip_clock = self.make_controller()
        self.assertEqual(grip.grip(), (True, "physical feedback complete"))
        self.assertEqual([(r.index, r.value) for r in grip_client.requests], [(1, 1), (1, 0)])
        self.assertIn(0.7, grip_clock.sleeps)

        release, release_client, _clock = self.make_controller()
        self.assertEqual(release.release(), (True, "physical feedback complete"))
        self.assertEqual([(r.index, r.value) for r in release_client.requests], [(2, 1), (2, 0)])

    def test_fallback_wait_remains_one_point_two_seconds(self):
        controller, _client, clock = self.make_controller(feedback=False)
        ok, reason = controller.grip()
        self.assertTrue(ok)
        self.assertIn("physical feedback not configured", reason)
        fallback_sleeps = [value for value in clock.sleeps if value == 0.05]
        self.assertGreaterEqual(len(fallback_sleeps), 24)


if __name__ == "__main__":
    unittest.main()
