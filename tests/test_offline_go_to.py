"""Manual "Đi tới" on the offline backend (real application core, simulated cell)."""

import unittest

from tests.test_offline_backend import OfflineBackendTestCase, wait_until
from tests.test_offline_xyz import threads_named


class OfflineGoToTests(OfflineBackendTestCase):
    def setUp(self):
        super().setUp()
        self.backend.set_app_enabled(True)

    def finish(self):
        self.assertTrue(wait_until(lambda: not threads_named("go-to-worker"), 60.0))
        state = self.backend._status_dict()["go_to"]
        self.assertEqual(state["state"], "done", state)

    def test_xyz_two_legs_reach_the_target(self):
        pose = self.backend.get_current_tcp_pose()
        target = [pose["pos"][0], pose["pos"][1] + 20.0, pose["pos"][2] - 20.0]
        self.assertEqual(self.backend.go_to_xyz(target, 20.0, pose["pos"], pose["rot"]), (True, ""))
        self.finish()
        for got, want in zip(self.backend.get_current_tcp_pose()["pos"], target):
            self.assertAlmostEqual(got, want, delta=0.75)

    def test_joints_reach_the_target(self):
        start = self.backend.get_current_joint()
        target = start[:6] + [start[6] + 5.0]
        self.assertEqual(self.backend.go_to_joints(target, 10.0, start), (True, ""))
        self.finish()
        for got, want in zip(self.backend.get_current_joint(), target):
            self.assertAlmostEqual(got, want, delta=0.6)

    def test_refused_while_the_app_is_disabled(self):
        start = self.backend.get_current_joint()
        self.backend.set_app_enabled(False)
        self.assertFalse(self.backend.go_to_joints(start, 10.0, start)[0])


if __name__ == "__main__":
    unittest.main()
