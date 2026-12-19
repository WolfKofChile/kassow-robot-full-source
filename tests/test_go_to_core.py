"""Manual "Đi tới" through the production core on in-memory fakes (nothing moves)."""

import unittest

import numpy as np

from tests.test_p1_xyz_step import CHAIN, HOME, FakeRobotApp, model_tcp
from tests.p1_fakes import start_harness


class GoToCase(unittest.TestCase):
    def setUp(self):
        self.app = start_harness(self, FakeRobotApp)
        self.app.streaming = True
        self.linear = self.app.fake_motion.move_linear_client
        self.joint = self.app.fake_motion.move_joint_client
        self.app.put(HOME)
        self.pos, self.rot = model_tcp(HOME)

    def wait(self):
        self.assertEqual(self.app.watcher.join("go-to-worker"), [], "go-to worker did not finish")

    def xyz(self, dx=0.0, dy=0.0, dz=0.0, speed=20.0, start=None):
        target = [a + b for a, b in zip(self.pos, (dx, dy, dz))]
        result = self.app.go_to_xyz(target, speed, start or self.pos, self.rot)
        self.wait()
        return result

    def joints(self, target, speed=10.0, start=None):
        result = self.app.go_to_joints(target, speed, HOME if start is None else start)
        self.wait()
        return result

    def sent(self):
        return self.linear.count() + self.joint.count()

    def state(self):
        return self.app._status_dict()["go_to"]


class JointsTests(GoToCase):
    def test_sends_one_movejoint_to_the_typed_target(self):
        target = [5.0] + HOME[1:]
        self.assertEqual(self.joints(target, 12.0), (True, ""))
        self.assertEqual(self.joint.count(), 1)
        np.testing.assert_allclose(self.joint.requests[0].jsconf, target)
        self.assertEqual(self.joint.requests[0].tvalue, 12.0)
        self.assertEqual(self.linear.count(), 0)
        self.assertEqual(self.state()["state"], "done")

    def test_out_of_range_is_refused_in_core(self):
        ok, reason = self.joints([0.0, -75.0] + HOME[2:])
        self.assertFalse(ok)
        self.assertIn("J2", reason)
        self.assertEqual(self.sent(), 0)

    def test_robot_moved_since_the_press_is_refused(self):
        self.app.put([0.6] + HOME[1:])
        self.joints([5.0] + HOME[1:])
        self.assertEqual(self.sent(), 0)
        self.assertEqual(self.state()["state"], "failed")
        self.assertIn("dời", self.state()["reason"])

    def test_missing_direct_kord_sends_nothing(self):
        self.app.fake_kord.is_live = False
        self.joints([5.0] + HOME[1:])
        self.assertEqual(self.sent(), 0)
        self.assertEqual(self.state()["state"], "failed")


class XyzTests(GoToCase):
    def test_down_is_sideways_then_down_with_one_orientation(self):
        self.assertEqual(self.xyz(dx=-10.0, dz=-20.0), (True, ""))
        self.assertEqual([list(np.round(r.pos, 3)) for r in self.linear.requests],
                         [list(np.round(np.add(self.pos, d), 3)) for d in ((-10, 0, 0), (-10, 0, -20))])
        for request in self.linear.requests:
            np.testing.assert_allclose(request.rot, self.rot, atol=1e-9)
            self.assertEqual(request.tvalue, 20.0)
        self.assertEqual(self.state()["state"], "done")

    def test_up_is_up_then_sideways(self):
        self.xyz(dx=-10.0, dz=20.0)
        self.assertEqual([list(np.round(r.pos, 3)) for r in self.linear.requests],
                         [list(np.round(np.add(self.pos, d), 3)) for d in ((0, 0, 20), (-10, 0, 20))])

    def test_limits_are_refused_in_core(self):
        for kw, word in ((dict(dx=300.1), "300"), (dict(dz=5.0, speed=50.1), "ốc độ")):
            ok, reason = self.xyz(**kw)
            self.assertFalse(ok)
            self.assertIn(word, reason)
        self.assertEqual(self.sent(), 0)

    def test_app_disabled_or_busy_sends_nothing(self):
        self.app.app_enabled = False
        self.assertFalse(self.xyz(dz=5.0)[0])
        self.app.app_enabled = True
        token = self.app._claim_command("manual", "other")
        self.assertFalse(self.xyz(dz=5.0)[0])
        self.app._release_command(token)
        self.assertEqual(self.sent(), 0)

    def test_robot_moved_since_the_press_is_refused(self):
        self.xyz(dz=5.0, start=[self.pos[0] + 1.2, self.pos[1], self.pos[2]])
        self.assertEqual(self.sent(), 0)
        self.assertIn("dời", self.state()["reason"])

    def test_tool_turned_since_the_press_is_refused(self):
        self.rot = [self.rot[0], self.rot[1], self.rot[2] + 0.8]
        self.xyz(dz=5.0)
        self.assertEqual(self.sent(), 0)

    def test_singular_path_is_refused_before_anything_is_sent(self):
        self.app.put([0.0] * 7)
        self.pos, self.rot = model_tcp([0.0] * 7)
        self.xyz(dz=-5.0)
        self.assertEqual(self.sent(), 0)
        self.assertEqual(self.state()["state"], "failed")

    def test_second_leg_is_checked_before_the_first_is_sent(self):
        calls = []
        original = self.app._go_to_path_check
        self.app._go_to_path_check = lambda joints, deltas: calls.append(len(deltas)) or original(joints, deltas)
        self.xyz(dx=-10.0, dz=-20.0)
        self.assertEqual(calls, [2, 1])

    def test_near_singular_caps_the_speed(self):
        for t in np.linspace(1.0, 0.0, 400):
            if 19.0 <= CHAIN.singularity(np.radians(HOME) * t).condition_number < 24.0:
                q = list(np.array(HOME) * t)
                break
        self.app.put(q)
        self.pos, self.rot = model_tcp(q)
        self.xyz(dx=1.0, speed=50.0)
        self.assertEqual(self.linear.count(), 1, self.app.gui.text())
        self.assertEqual(self.linear.requests[0].tvalue, 10.0)

    def after_first_leg(self, action):
        move = self.linear.on_call

        def on_call(request):
            move(request)
            if self.linear.count() == 1:
                action()
        self.linear.on_call = on_call
        self.xyz(dx=-10.0, dz=-20.0)

    def test_abort_during_the_first_leg_prevents_the_second(self):
        self.after_first_leg(self.app.request_abort)
        self.assertEqual(self.linear.count(), 1)
        self.assertEqual(self.state()["state"], "failed")

    def test_disabling_the_app_during_the_first_leg_prevents_the_second(self):
        self.after_first_leg(lambda: self.app.set_app_enabled(False))
        self.assertEqual(self.linear.count(), 1)

    def test_failed_first_leg_prevents_the_second(self):
        self.linear.on_call = lambda request: setattr(self.app, "app_enabled", True)  # the robot never moves
        self.app.streaming = True
        self.xyz(dx=-10.0, dz=-20.0)
        self.assertEqual(self.linear.count(), 1)
        self.assertEqual(self.state()["state"], "failed")

    def test_missing_model_fails_closed(self):
        self.app._kinematics, self.app._kinematics_error = None, "no model"
        self.xyz(dz=5.0)
        self.assertEqual(self.sent(), 0)

    def test_no_mqtt(self):
        seen = []
        self.app._mqtt_publish = lambda *a, **k: seen.append(a)
        self.xyz(dz=5.0)
        self.joints([5.0] + HOME[1:])
        self.assertEqual([a for a in seen if a and a[0] in ("completed", "fault")], [])


if __name__ == "__main__":
    unittest.main()
