"""Suggested camera-pick limits from a reach check (pure scan logic, fake reach)."""

import unittest

from kr810_gui.camera_pick.limits import suggest_limits


def reach(x_max=30.0, y_min=-8.0, corner=None):
    def ok(dx, dy):
        if dx > x_max or dy < y_min:
            return False
        if corner and not corner(dx, dy):
            return False
        return True
    return ok


class LimitTests(unittest.TestCase):
    def test_one_sided_reach(self):
        lim = suggest_limits(reach(), caps=(150.0, 25.0), step_mm=5.0)
        self.assertEqual(lim, {"x": [-150.0, 30.0], "y": [-5.0, 25.0]})

    def test_corner_shrinks_a_side(self):
        lim = suggest_limits(reach(corner=lambda dx, dy: not (dx > 20 and dy < -4)), caps=(150.0, 25.0), step_mm=5.0)
        for dx in lim["x"]:
            for dy in lim["y"]:
                self.assertTrue(reach(corner=lambda a, b: not (a > 20 and b < -4))(dx, dy), (dx, dy))
        self.assertLess(lim["x"][0], 0.0)
        self.assertGreater(lim["x"][1], 0.0)

    def test_nothing_reachable(self):
        self.assertIsNone(suggest_limits(lambda dx, dy: dx == 0 and dy == 0, caps=(150.0, 25.0), step_mm=5.0))


if __name__ == "__main__":
    unittest.main()
