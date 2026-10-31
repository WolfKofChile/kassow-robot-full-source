"""Telemetry recording and analysis (pure; offline backend for integration)."""

import json
import math
import tempfile
import time
import unittest
from pathlib import Path

from kr810_gui.offline.backend import OfflineBackend
from kr810_gui.offline.sandbox import demo_task_kwargs
from kr810_gui.runtime.mqtt_flow_config import MqttFlowConfigRepository
from kr810_gui.telemetry import CycleRecorder, RecordingMotion
from kr810_gui.telemetry.analysis import (
    iso9283_orientation,
    iso9283_position,
    load_cycles,
    recent_cycles,
    stats,
    summarize,
    to_markdown,
    write_csv,
    write_station_csv,
)
from tests.test_offline_backend import FakeGui, wait_until


class StatisticsTests(unittest.TestCase):
    def test_stats_sample_std_and_quantiles(self):
        s = stats([1.0, 2.0, 3.0, 4.0, None])
        self.assertEqual(s["n"], 4)
        self.assertAlmostEqual(s["mean"], 2.5)
        self.assertAlmostEqual(s["std"], math.sqrt(5.0 / 3.0))
        self.assertAlmostEqual(s["median"], 2.5)
        self.assertEqual(stats([])["n"], 0)

    def test_iso9283_position_matches_hand_calculation(self):
        commanded = [0.0, 0.0, 0.0]
        measured = [[1.0, 0.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, -1.0, 0.0]]
        result = iso9283_position([[x + 0.5, y, z] for x, y, z in measured], commanded)
        # barycentre (0.5, 0, 0) -> AP = 0.5; every l_j = 1 -> l_bar = 1, S_l = 0 -> RP = 1
        self.assertAlmostEqual(result["AP_mm"], 0.5)
        self.assertAlmostEqual(result["l_bar_mm"], 1.0)
        self.assertAlmostEqual(result["S_l_mm"], 0.0)
        self.assertAlmostEqual(result["RP_mm"], 1.0)
        self.assertEqual(result["n"], 4)

    def test_iso9283_position_with_spread(self):
        measured = [[0, 0, 0], [2, 0, 0], [0, 0, 0], [2, 0, 0], [1, 0, 0]]
        result = iso9283_position(measured, [1, 0, 0])
        # mean (1,0,0): AP 0; l = [1,1,1,1,0] -> l_bar 0.8, S_l = sqrt(0.8/4)=0.4472
        self.assertAlmostEqual(result["AP_mm"], 0.0)
        self.assertAlmostEqual(result["l_bar_mm"], 0.8)
        self.assertAlmostEqual(result["S_l_mm"], math.sqrt(0.2))
        self.assertAlmostEqual(result["RP_mm"], 0.8 + 3 * math.sqrt(0.2))

    def test_iso9283_orientation_wraps_angles(self):
        result = iso9283_orientation([[179.9, 0, 0], [-179.9, 0, 0]], [180.0, 0, 0])
        self.assertAlmostEqual(result["AP_deg"][0], 0.0, places=6)
        self.assertAlmostEqual(result["S_deg"][0], math.sqrt(0.02), places=6)


class RecorderTests(unittest.TestCase):
    def test_cycle_file_contains_ordered_records_and_is_rate_limited(self):
        with tempfile.TemporaryDirectory() as tmp:
            recorder = CycleRecorder(tmp, sample_hz=10.0)
            cycle_id = recorder.start_cycle(direction="A_TO_B", backend="TEST")
            self.assertTrue(cycle_id.endswith("_AB_001"))
            for _ in range(20):
                recorder.sample([0.0] * 7, [1, 2, 3], [180, 0, 0])
            recorder.event("step", step="STEP_1", message="m")
            recorder.end_cycle("completed")
            recorder.sample([0.0] * 7)  # after end: ignored
            recorder.close()
            files = list(Path(tmp).glob("*/*.jsonl"))
            self.assertEqual(len(files), 1)
            kinds = [json.loads(line)["kind"] for line in files[0].read_text().splitlines()]
            self.assertEqual(kinds[0], "cycle_start")
            self.assertEqual(kinds[-1], "cycle_end")
            self.assertLessEqual(kinds.count("sample"), 2)

    def test_recorder_never_raises_into_caller(self):
        recorder = CycleRecorder("/proc/forbidden/telemetry")  # unwritable
        recorder.start_cycle(direction="A_TO_B")
        recorder.event("step", value=object())
        recorder.end_cycle("completed")
        recorder.close()
        self.assertTrue(recorder.last_error)

    def test_recording_motion_measures_arrival_error(self):
        class Motion:
            def move_linear(self, pos, rot, speed, name, watchdog):
                return True, "arrived"

            def move_joint(self, target, speed, name):
                return True, "arrived"

        events = []

        class Recorder:
            def event(self, kind, **fields):
                events.append((kind, fields))

        proxy = RecordingMotion(
            Motion(),
            Recorder(),
            get_joints=lambda: [1.0] * 7,
            get_tcp_pose=lambda: {"pos": [3.0, 4.0, 0.0], "rot": [179.0, 0.0, 0.0]},
        )
        proxy.move_linear([0, 0, 0], [-179.0, 0, 0], 20, "MOVELINEAR DESCEND A", 30)
        proxy.move_joint([0.0] * 7, 10, "MOVEJOINT")
        self.assertAlmostEqual(events[0][1]["error_p_mm"], 5.0)
        self.assertAlmostEqual(events[0][1]["error_r_max_deg"], 2.0)
        self.assertAlmostEqual(events[1][1]["error_j_max_deg"], 1.0)


class OfflineTelemetryTests(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self._tmp.name) / "telemetry"
        self.backend = OfflineBackend(
            time_scale=50.0,
            joint_noise_deg=0.0,
            tcp_noise_mm=0.05,
            seed=7,
            mqtt_flow_repository=MqttFlowConfigRepository(Path(self._tmp.name) / "route.json"),
            telemetry_dir=self.dir,
        )
        self.gui = FakeGui()
        self.backend.set_gui(self.gui)
        self.assertTrue(wait_until(self.backend.kord_feedback_live, 5.0))
        self.backend.set_app_enabled(True)

    def tearDown(self):
        self.backend.shutdown()
        self._tmp.cleanup()

    def run_manual(self, direction):
        self.assertTrue(self.backend.run_phase1_pick_place(**demo_task_kwargs(), direction=direction))
        self.assertTrue(wait_until(lambda: not self.backend._task_thread_active(), 30.0))

    def test_cycles_are_recorded_and_analysed(self):
        self.run_manual("A_TO_B")
        self.run_manual("B_TO_A")
        self.backend.robot.reject_next_motion = True
        self.run_manual("A_TO_B")
        self.backend.reset_task()

        self.assertTrue(self.backend.start_mqtt_pick_place_process("export", **demo_task_kwargs()))
        time.sleep(0.05)
        self.backend.simulate_trigger()
        self.assertTrue(wait_until(lambda: self.backend.mqtt_workflow.snapshot()["mqtt_flow_state"] == "DONE"))
        self.assertTrue(wait_until(lambda: not self.backend._task_thread_active(), 10.0))
        self.backend.telemetry.flush()

        cycles = load_cycles(self.dir)
        self.assertEqual(len(cycles), 4)
        summary = summarize(cycles)
        self.assertEqual(summary["completed"], 3)
        self.assertAlmostEqual(summary["success_rate"], 0.75)
        self.assertEqual(list(summary["failures_by_step"]), ["STEP_1_MOVEJOINT_A_PRIME"])
        self.assertEqual(set(summary["cycle_time_by_direction"]), {"A_TO_B", "B_TO_A"})
        self.assertEqual(
            set(summary["step_durations"]),
            {"STEP_1_MOVEJOINT_A_PRIME", "STEP_2_PICK_A_LINEAR", "STEP_3_MOVEJOINT_B_PRIME",
             "STEP_4_PLACE_B_LINEAR", "STEP_5_HOME",
             "STEP_1_MOVEJOINT_B_PRIME", "STEP_2_PICK_B_LINEAR", "STEP_3_MOVEJOINT_A_PRIME",
             "STEP_4_PLACE_A_LINEAR"},
        )
        self.assertEqual(summary["step_durations"]["STEP_5_HOME"]["n"], 3)
        # three completed cycles -> three arrivals at A and three at B
        self.assertEqual(summary["stations"]["A"]["position"]["n"], 3)
        self.assertEqual(summary["stations"]["B"]["position"]["n"], 3)
        self.assertLess(summary["stations"]["A"]["position"]["AP_mm"], 0.75)

        mqtt_row = [r for r in summary["rows"] if r["mode"] == "mqtt"][0]
        self.assertTrue(mqtt_row["job_id"].startswith("EXP_"))
        self.assertGreaterEqual(mqtt_row["trigger_to_first_motion_s"], 0.0)
        self.assertGreaterEqual(mqtt_row["trigger_to_done_s"], mqtt_row["duration_s"] * 0.5)
        self.assertEqual(summary["latency"]["trigger_to_done_s"]["n"], 1)

        report = to_markdown(summary)
        self.assertIn("ISO 9283", report)
        self.assertIn("| A_TO_B |", report)
        csv_path = write_csv(summary, Path(self._tmp.name) / "cycles.csv")
        self.assertEqual(len(csv_path.read_text().splitlines()), 5)
        station_csv = write_station_csv(summary, Path(self._tmp.name) / "stations.csv")
        self.assertEqual(len(station_csv.read_text().splitlines()), 7)

        history = self.backend.cycle_history(limit=2)
        self.assertEqual(len(history), 2)
        self.assertEqual(history[0]["mode"], "mqtt")
        self.assertEqual(recent_cycles(self.dir, limit=10)[-1]["direction"], "A_TO_B")

    def test_offline_backend_without_directory_records_nothing(self):
        backend = OfflineBackend(time_scale=50.0, mqtt_flow_repository=MqttFlowConfigRepository(
            Path(self._tmp.name) / "r2.json"))
        try:
            self.assertFalse(backend.telemetry.enabled)
            self.assertEqual(backend.cycle_history(), [])
        finally:
            backend.shutdown()


if __name__ == "__main__":
    unittest.main()
