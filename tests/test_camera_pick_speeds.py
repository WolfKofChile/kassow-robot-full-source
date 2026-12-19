"""Operator speeds for the camera pick: validation, saved file (spec 2026-12-09-camera-pick-speeds)."""

import json
import math
import tempfile
import unittest
from pathlib import Path

from kr810_gui.camera_pick.speeds import defaults, load_speeds, save_speeds, validate_speeds

GOOD = {"joint_deg_s": 20.0, "linear_mm_s": 40.0, "descent_mm_s": 20.0}


class SpeedsTests(unittest.TestCase):
    def test_defaults_are_the_old_constants(self):
        self.assertEqual(defaults(), GOOD)

    def test_ranges_edges_accepted(self):
        for d in ({"joint_deg_s": 1, "linear_mm_s": 1, "descent_mm_s": 1},
                  {"joint_deg_s": 30, "linear_mm_s": 100, "descent_mm_s": 50}):
            out, reason = validate_speeds(d)
            self.assertEqual(out, {k: float(v) for k, v in d.items()}, reason)

    def test_rounded_to_a_tenth(self):
        out, _ = validate_speeds(dict(GOOD, linear_mm_s=33.333))
        self.assertEqual(out["linear_mm_s"], 33.3)

    def test_refused_not_clamped(self):
        for key, bad in (("joint_deg_s", 0), ("joint_deg_s", 30.1), ("linear_mm_s", 100.5), ("descent_mm_s", 50.1),
                         ("descent_mm_s", 0.5), ("linear_mm_s", math.nan), ("linear_mm_s", math.inf),
                         ("joint_deg_s", "20"), ("joint_deg_s", True), ("joint_deg_s", None)):
            with self.subTest(key=key, bad=bad):
                out, reason = validate_speeds(dict(GOOD, **{key: bad}))
                self.assertIsNone(out)
                self.assertTrue(reason)
        for d in ({k: v for k, v in GOOD.items() if k != "descent_mm_s"}, dict(GOOD, extra=1.0), [20, 40, 20], None):
            with self.subTest(d=d):
                self.assertIsNone(validate_speeds(d)[0])

    def test_save_load_round_trip(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "sub" / "camera_pick_speeds.json"
            want = {"joint_deg_s": 12.5, "linear_mm_s": 20.0, "descent_mm_s": 10.0}
            save_speeds(path, want)
            self.assertEqual(load_speeds(path), (want, []))
            self.assertEqual([p.name for p in path.parent.iterdir()], [path.name])   # no temp file left

    def test_missing_file_gives_defaults_silently(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(load_speeds(Path(tmp) / "none.json"), (GOOD, []))

    def test_bad_file_falls_back_per_key_with_warnings(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "s.json"
            path.write_text("{not json")
            speeds, warnings = load_speeds(path)
            self.assertEqual(speeds, GOOD)
            self.assertEqual(len(warnings), 1)
            path.write_text(json.dumps({"joint_deg_s": 15, "linear_mm_s": 400, "descent_mm_s": "fast"}))
            speeds, warnings = load_speeds(path)
            self.assertEqual(speeds, {"joint_deg_s": 15.0, "linear_mm_s": 40.0, "descent_mm_s": 20.0})
            self.assertEqual(len(warnings), 2)
            path.write_text(json.dumps({"joint_deg_s": 15}))
            speeds, warnings = load_speeds(path)
            self.assertEqual(speeds["joint_deg_s"], 15.0)
            self.assertEqual(len(warnings), 2)   # two keys missing


if __name__ == "__main__":
    unittest.main()
