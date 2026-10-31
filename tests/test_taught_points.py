import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from kr810_gui.runtime.taught_points import (
    TaughtPointRepository,
    TaughtPointsFormatError,
    TaughtPointsNotFoundError,
    TaughtPointsValidationError,
    validate_vertical_pair,
)


REAL_RUNTIME_PATH = Path.home() / ".config" / "kr810_control" / "phase1_points.json"
ORIGINAL_IS_FILE = Path.is_file
ORIGINAL_READ_TEXT = Path.read_text
ORIGINAL_WRITE_TEXT = Path.write_text
ORIGINAL_REPLACE = Path.replace


def compatible_data():
    return {
        "point_a": [1, 2.125, -3.5, 4, 5.0001, 6, 7],
        "point_a_prime": [1.1, 2.2, -3.3, 4.4, 5.5, 6.6, 7.7],
        "point_b": [-1, -2, -3, -4, -5, -6, -7],
        "point_b_prime": [-1.25, -2.5, -3.75, -4, -5, -6, -7],
        "point_a_tcp": {"pos": [100.125, 200, 300], "rot": [179.0, 0, -179.0]},
        "point_a_prime_tcp": {"pos": [108.125, 208, 310], "rot": [-179.0, 0, 179.0]},
        "point_b_tcp": {"pos": [-400.5, 50.25, 125.75], "rot": [10, 20, 30]},
        "point_b_prime_tcp": {"pos": [-392.5, 58.25, 135.75], "rot": [15, 25, 35]},
        "point_a_ready": True,
        "point_a_prime_ready": True,
        "point_b_ready": True,
        "point_b_prime_ready": True,
        "speed_deg_s": 10.125,
        "cartesian_speed_mm_s": 20.875,
        "legacy_metadata": {"preserve": 123.456789},
        "approach_height_mm": 80.0,
        "safe_transit_margin_mm": 50.0,
    }


class TaughtPointRepositoryTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.path = Path(self.temporary.name) / "phase1_points.json"
        self.assertNotEqual(self.path, REAL_RUNTIME_PATH)

        def forbid_is_file(path):
            if path == REAL_RUNTIME_PATH:
                raise AssertionError("test attempted to inspect the real taught-point file")
            return ORIGINAL_IS_FILE(path)

        def forbid_read_text(path, *args, **kwargs):
            if path == REAL_RUNTIME_PATH:
                raise AssertionError("test attempted to read the real taught-point file")
            return ORIGINAL_READ_TEXT(path, *args, **kwargs)

        def forbid_write_text(path, *args, **kwargs):
            if path == REAL_RUNTIME_PATH or path.parent == REAL_RUNTIME_PATH.parent:
                raise AssertionError("test attempted to write beside the real taught-point file")
            return ORIGINAL_WRITE_TEXT(path, *args, **kwargs)

        def forbid_replace(path, target):
            if Path(target) == REAL_RUNTIME_PATH:
                raise AssertionError("test attempted to replace the real taught-point file")
            return ORIGINAL_REPLACE(path, target)

        self.patchers = [
            mock.patch.object(Path, "is_file", forbid_is_file),
            mock.patch.object(Path, "read_text", forbid_read_text),
            mock.patch.object(Path, "write_text", forbid_write_text),
            mock.patch.object(Path, "replace", forbid_replace),
        ]
        for patcher in self.patchers:
            patcher.start()

    def tearDown(self):
        for patcher in reversed(self.patchers):
            patcher.stop()
        self.temporary.cleanup()

    def write_json(self, value):
        self.path.write_text(json.dumps(value), encoding="utf-8")

    def test_loads_current_format_and_preserves_every_numeric_value(self):
        expected = compatible_data()
        self.write_json(expected)
        loaded = TaughtPointRepository(self.path).load(require_complete=True)
        self.assertEqual(loaded, expected)
        self.assertEqual(loaded["point_a"][1], 2.125)
        self.assertEqual(loaded["point_b_tcp"]["pos"][0], -400.5)
        self.assertEqual(loaded["legacy_metadata"]["preserve"], 123.456789)

    def test_partial_older_a_b_data_remains_load_compatible(self):
        partial = {
            "point_a": [1, 2, 3, 4, 5, 6, 7],
            "point_b": [7, 6, 5, 4, 3, 2, 1],
            "point_a_ready": True,
            "point_b_ready": True,
        }
        self.write_json(partial)
        self.assertEqual(TaughtPointRepository(self.path).load(), partial)

    def test_missing_file_is_explicit_and_optional_load_returns_empty(self):
        repository = TaughtPointRepository(self.path)
        with self.assertRaises(TaughtPointsNotFoundError):
            repository.load()
        self.assertEqual(repository.load_optional(), {})

    def test_malformed_json_and_non_object_root_fail_clearly(self):
        self.path.write_text("{broken", encoding="utf-8")
        with self.assertRaisesRegex(TaughtPointsFormatError, "malformed"):
            TaughtPointRepository(self.path).load()

        self.write_json([1, 2, 3])
        with self.assertRaisesRegex(TaughtPointsFormatError, "root"):
            TaughtPointRepository(self.path).load()

    def test_missing_required_point_fields_fail_complete_validation(self):
        self.write_json({"point_a": [1, 2, 3, 4, 5, 6, 7]})
        with self.assertRaisesRegex(TaughtPointsValidationError, "missing required"):
            TaughtPointRepository(self.path).load(require_complete=True)

    def test_invalid_joint_and_tcp_structures_are_rejected(self):
        repository = TaughtPointRepository(self.path)
        with self.assertRaisesRegex(TaughtPointsValidationError, "7-number"):
            repository.validate({"point_a": [1, 2]})
        with self.assertRaisesRegex(TaughtPointsValidationError, "pos and rot"):
            repository.validate({"point_a_tcp": {"pos": [1, 2, 3]}})

    def test_explicit_save_round_trip_uses_only_temporary_file(self):
        expected = compatible_data()
        repository = TaughtPointRepository(self.path)
        self.assertTrue(repository.save(expected, require_complete=True))
        self.assertEqual(repository.load(require_complete=True), expected)
        self.assertTrue(self.path.is_file())

    def test_update_preserves_unknown_and_unmodified_fields(self):
        initial = compatible_data()
        self.write_json(initial)
        repository = TaughtPointRepository(self.path)
        updated = repository.update(speed=12.5)
        self.assertEqual(updated["speed_deg_s"], 12.5)
        self.assertEqual(updated["point_a"], initial["point_a"])
        self.assertEqual(updated["legacy_metadata"], initial["legacy_metadata"])
        self.assertEqual(updated["approach_height_mm"], 80.0)
        self.assertEqual(updated["safe_transit_margin_mm"], 50.0)

    def test_vertical_pair_preserves_existing_tolerances_and_wrapping(self):
        station = {"pos": [100.0, 200.0, 300.0], "rot": [179.0, 0.0, -179.0]}
        boundary = {"pos": [108.0, 208.0, 310.0], "rot": [-176.0, 5.0, 176.0]}
        ok, _detail = validate_vertical_pair("A", station, "A'", boundary)
        self.assertTrue(ok)

        too_low = {"pos": [100.0, 200.0, 309.999], "rot": station["rot"]}
        self.assertFalse(validate_vertical_pair("A", station, "A'", too_low)[0])

        too_far_xy = {"pos": [108.001, 200.0, 310.0], "rot": station["rot"]}
        self.assertFalse(validate_vertical_pair("A", station, "A'", too_far_xy)[0])

        wrong_rotation = {"pos": [100.0, 200.0, 310.0], "rot": [184.001, 0.0, -179.0]}
        self.assertFalse(validate_vertical_pair("A", station, "A'", wrong_rotation)[0])

    def test_b_and_b_prime_keep_the_same_semantic_relationship(self):
        station_b = {"pos": [-400.0, 50.0, 125.0], "rot": [10.0, 20.0, 30.0]}
        approach_b = {"pos": [-400.0, 50.0, 135.0], "rot": [10.0, 20.0, 30.0]}
        ok, detail = validate_vertical_pair("B", station_b, "B'", approach_b)
        self.assertTrue(ok, detail)


if __name__ == "__main__":
    unittest.main()
