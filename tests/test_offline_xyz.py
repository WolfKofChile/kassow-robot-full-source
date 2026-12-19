"""S3-S5 on the offline backend (real application core, simulated cell).

Proof on the offline backend before any physical test (AGENTS.md). The
simulator is not kinematically consistent (its TCP and joints are moved
separately), so S4 must *refuse* here: that is the fail-closed behaviour on
a model/controller mismatch. Offline results are not robot measurements.
"""

import threading
import time
import unittest

from tests.test_offline_backend import OfflineBackendTestCase, wait_until


def threads_named(prefix):
    return [t for t in threading.enumerate() if t.name.startswith(prefix)]


# The simulator runs time_scale = 50x faster: 1 mm/s held ~0.4 s moves ~20 mm.
# (At 20 mm/s it would move ~400 mm and correctly stop at the S5 singularity
# guard as the arm straightens - not what these tests are about.)
JOG_MM_S = 1.0


class OfflineXyzTests(OfflineBackendTestCase):
    def setUp(self):
        super().setUp()
        self.backend.set_app_enabled(True)

    def tcp(self):
        return self.backend.get_current_tcp_pose()["pos"]

    def wait_step(self):
        self.assertTrue(wait_until(lambda: not threads_named("cartesian-step-worker"), 30.0))

    def test_s3_linear_step_moves_the_simulated_tcp(self):
        before = self.tcp()
        self.assertTrue(self.backend.cartesian_step(0.0, 0.0, 5.0, speed_mm_s=20.0))
        self.wait_step()
        self.assertIn("arrived", self.gui.text())
        self.assertAlmostEqual(self.tcp()[2] - before[2], 5.0, delta=0.75)

    def flange_mm(self, joints):
        import numpy as np
        from kr810_gui.kinematics import load_kr810_chain

        return load_kr810_chain().forward(np.radians(joints))[:3, 3] * 1000.0

    def test_s3_step_also_moves_the_joints_so_the_3d_model_follows(self):
        before = self.backend.get_current_joint()
        self.assertTrue(self.backend.cartesian_step(0.0, 0.0, 5.0, speed_mm_s=20.0))
        self.wait_step()
        after = self.backend.get_current_joint()
        self.assertGreater(max(abs(a - b) for a, b in zip(after, before)), 0.05, "joints (3D model) did not move")
        moved = self.flange_mm(after) - self.flange_mm(before)
        self.assertAlmostEqual(moved[2], 5.0, delta=0.5)
        self.assertLess(abs(moved[0]) + abs(moved[1]), 0.5)

    def test_s5_jog_also_moves_the_joints(self):
        before = self.backend.get_current_joint()
        self.assertTrue(self.backend.jog_linear(1, JOG_MM_S))
        for _ in range(4):
            time.sleep(0.1)
            self.assertTrue(self.backend.jog_linear_keepalive(1))
        self.backend.stop_jog()
        time.sleep(0.1)
        moved = self.flange_mm(self.backend.get_current_joint()) - self.flange_mm(before)
        self.assertGreater(moved[1], 1.0, "joints did not follow the BASE Y jog")
        self.assertLess(abs(moved[0]) + abs(moved[2]), 0.25 * moved[1])

    def test_s4_joint_step_fails_closed_on_the_inconsistent_simulator(self):
        self.assertFalse(self.backend.joint_step_availability()[0], "no tool offset: mode must be locked")
        self.backend.tool_offset_mm = (0.0, 0.0, 0.0)
        self.assertTrue(self.backend.cartesian_step(0.0, 0.0, 5.0, mode="joint", joint_speed_deg_s=10.0))
        self.wait_step()
        self.assertIn("disagree", self.gui.text())

    def test_s5_cartesian_jog_selects_base_moves_and_stops(self):
        before = self.tcp()
        self.assertTrue(self.backend.jog_linear(0, JOG_MM_S))
        for _ in range(4):  # the operator holds X+ for ~0.4 s
            time.sleep(0.1)
            self.assertTrue(self.backend.jog_linear_keepalive(0))
        self.backend.stop_jog()
        self.assertEqual(self.backend.robot.jogging_frame, 1, "BASE was not selected")
        moved = self.tcp()[0] - before[0]
        self.assertGreater(moved, 1.0, "the simulated TCP did not move along BASE X")
        time.sleep(0.2)
        self.assertAlmostEqual(self.tcp()[0], before[0] + moved, delta=0.5)  # stopped

    def test_s5_cartesian_jog_deadman_stops_without_keepalive(self):
        self.assertTrue(self.backend.jog_linear(1, JOG_MM_S))
        self.assertTrue(wait_until(lambda: self.backend.jog_linear_axis is None, 2.0), "dead-man did not stop the jog")
        self.assertIn("dead-man", self.gui.text())


if __name__ == "__main__":
    unittest.main()
