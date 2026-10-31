import unittest
from pathlib import Path

from kr810_gui.simulation.cli import (
    LIVE_CONFIRMATION,
    _encode_action_payload,
    _observe_test_start,
    main,
)
from kr810_gui.simulation.peripherals import PeripheralSimulationCore


EXPORT_JOB = "EXP_20260816_150000"
IMPORT_JOB = "IMP_20260816_150001"


def process_payload(event, process, job_id):
    return (
        '{"event":"%s","process":"%s","job_id":"%s",'
        '"source":"kr810_app","timestamp":100}'
    ) % (event, process, job_id)


class PeripheralSimulationCoreTests(unittest.TestCase):
    def make_core(self, **updates):
        values = {
            "ready_settle_sec": 0.5,
            "conveyor_delay_sec": 1.5,
        }
        values.update(updates)
        return PeripheralSimulationCore(**values)

    def test_export_start_proposes_ready_with_matching_job(self):
        core = self.make_core()
        actions = core.handle_message(
            core.export_topic,
            process_payload("export_start", "export", EXPORT_JOB),
            wall_time=100.0,
            monotonic_time=10.0,
        )
        self.assertEqual(len(actions), 1)
        self.assertEqual(actions[0].topic, core.sensor_interlock_topic)
        self.assertEqual(
            actions[0].payload,
            {
                "event": "export_ready",
                "process": "export",
                "job_id": EXPORT_JOB,
                "source": "kr810_peripheral_sim",
                "timestamp": 100.0,
            },
        )

    def test_import_start_uses_import_ready(self):
        core = self.make_core()
        actions = core.handle_message(
            core.import_topic,
            process_payload("import_start", "import", IMPORT_JOB),
            wall_time=100.0,
            monotonic_time=10.0,
        )
        self.assertEqual(actions[0].payload["event"], "import_ready")
        self.assertEqual(actions[0].payload["job_id"], IMPORT_JOB)

    def test_real_off_then_fresh_on_proposes_item_and_delayed_conveyor_stop(self):
        core = self.make_core()
        core.handle_message(core.raw_sensor_topic, "OFF", retained=True)
        core.handle_message(
            core.export_topic,
            process_payload("export_start", "export", EXPORT_JOB),
            wall_time=100.0,
            monotonic_time=10.0,
        )
        item = core.handle_message(
            core.raw_sensor_topic,
            "ON",
            retained=False,
            wall_time=101.0,
            monotonic_time=11.0,
        )
        self.assertEqual([action.payload["event"] for action in item], ["item_at_station"])
        self.assertEqual(core.tick(wall_time=102.0, monotonic_time=12.4), [])
        stopped = core.tick(wall_time=103.0, monotonic_time=12.5)
        self.assertEqual([action.payload["event"] for action in stopped], ["conveyor_stopped"])
        self.assertEqual(stopped[0].topic, core.conveyor_topic)
        self.assertEqual(core.tick(wall_time=104.0, monotonic_time=20.0), [])

    def test_retained_on_never_releases_item_interlock(self):
        core = self.make_core()
        core.handle_message(core.raw_sensor_topic, "OFF", retained=True)
        core.handle_message(
            core.export_topic,
            process_payload("export_start", "export", EXPORT_JOB),
            wall_time=100.0,
            monotonic_time=10.0,
        )
        self.assertEqual(
            core.handle_message(
                core.raw_sensor_topic,
                "ON",
                retained=True,
                monotonic_time=11.0,
            ),
            [],
        )
        self.assertEqual(core.tick(monotonic_time=20.0), [])

    def test_detect_only_accepts_one_fresh_exact_payload_per_job(self):
        core = self.make_core(
            raw_sensor_topic="MASTER",
            sensor_trigger_mode="detect-only",
            detected_payload="CONVOFF",
        )
        self.assertEqual(
            core.handle_message(
                core.raw_sensor_topic,
                "CONVOFF",
                retained=False,
                wall_time=99.0,
                monotonic_time=9.0,
            ),
            [],
        )
        core.handle_message(
            core.export_topic,
            process_payload("export_start", "export", EXPORT_JOB),
            wall_time=100.0,
            monotonic_time=10.0,
        )
        self.assertEqual(
            core.handle_message(
                core.raw_sensor_topic,
                "CONVOFF",
                retained=False,
                wall_time=100.1,
                monotonic_time=10.1,
            ),
            [],
        )
        self.assertEqual(
            core.handle_message(
                core.raw_sensor_topic,
                "CONVON",
                retained=False,
                wall_time=101.0,
                monotonic_time=11.0,
            ),
            [],
        )
        item = core.handle_message(
            core.raw_sensor_topic,
            "CONVOFF",
            retained=False,
            wall_time=101.0,
            monotonic_time=11.0,
        )
        self.assertEqual([action.payload["event"] for action in item], ["item_at_station"])
        self.assertEqual(
            core.handle_message(
                core.raw_sensor_topic,
                "CONVOFF",
                retained=False,
                wall_time=101.1,
                monotonic_time=11.1,
            ),
            [],
        )

    def test_detect_only_rejects_retained_detection(self):
        core = self.make_core(
            sensor_trigger_mode="detect-only", detected_payload="CONVOFF"
        )
        core.handle_message(
            core.export_topic,
            process_payload("export_start", "export", EXPORT_JOB),
            wall_time=100.0,
            monotonic_time=10.0,
        )
        self.assertEqual(
            core.handle_message(
                core.raw_sensor_topic,
                "CONVOFF",
                retained=True,
                wall_time=101.0,
                monotonic_time=11.0,
            ),
            [],
        )
        self.assertFalse(core.item_sent)

    def test_on_too_soon_requires_a_new_safe_off_baseline(self):
        core = self.make_core()
        core.handle_message(core.raw_sensor_topic, "OFF", retained=True)
        core.handle_message(
            core.export_topic,
            process_payload("export_start", "export", EXPORT_JOB),
            wall_time=100.0,
            monotonic_time=10.0,
        )
        self.assertEqual(
            core.handle_message(core.raw_sensor_topic, "ON", monotonic_time=10.1), []
        )
        self.assertEqual(
            core.handle_message(core.raw_sensor_topic, "ON", monotonic_time=11.0), []
        )
        core.handle_message(core.raw_sensor_topic, "OFF", monotonic_time=11.1)
        actions = core.handle_message(core.raw_sensor_topic, "ON", monotonic_time=11.2)
        self.assertEqual(actions[0].payload["event"], "item_at_station")

    def test_terminal_event_cancels_pending_conveyor_stop(self):
        core = self.make_core()
        core.handle_message(core.raw_sensor_topic, "OFF", retained=True)
        core.handle_message(
            core.export_topic,
            process_payload("export_start", "export", EXPORT_JOB),
            wall_time=100.0,
            monotonic_time=10.0,
        )
        core.handle_message(core.raw_sensor_topic, "ON", monotonic_time=11.0)
        core.handle_message(
            core.export_topic,
            process_payload("export_aborted", "export", EXPORT_JOB),
            wall_time=100.0,
            monotonic_time=11.1,
        )
        self.assertEqual(core.tick(monotonic_time=20.0), [])

    def test_successful_done_translates_to_one_plain_convon(self):
        core = self.make_core(
            raw_sensor_topic="MASTER",
            sensor_trigger_mode="detect-only",
            detected_payload="CONVOFF",
            conveyor_command_topic="MASTER",
            conveyor_resume_payload="CONVON",
        )
        core.handle_message(
            core.export_topic,
            process_payload("export_start", "export", EXPORT_JOB),
            wall_time=100.0,
            monotonic_time=10.0,
        )
        core.handle_message(
            core.raw_sensor_topic,
            "CONVOFF",
            wall_time=101.0,
            monotonic_time=11.0,
        )
        core.tick(wall_time=103.0, monotonic_time=12.5)
        self.assertEqual(
            core.handle_message(
                core.export_topic,
                process_payload("export_done", "export", EXPORT_JOB),
                retained=True,
                wall_time=103.0,
                monotonic_time=12.9,
            ),
            [],
        )
        self.assertEqual(core.active, {"process": "export", "job_id": EXPORT_JOB})
        resume = core.handle_message(
            core.export_topic,
            process_payload("export_done", "export", EXPORT_JOB),
            wall_time=103.0,
            monotonic_time=13.0,
        )
        self.assertEqual(len(resume), 1)
        self.assertEqual(resume[0].topic, "MASTER")
        self.assertEqual(resume[0].payload, "CONVON")
        self.assertEqual(_encode_action_payload(resume[0].payload), "CONVON")
        self.assertEqual(core.active, None)
        self.assertEqual(
            core.handle_message(
                core.export_topic,
                process_payload("export_done", "export", EXPORT_JOB),
                wall_time=103.1,
                monotonic_time=13.1,
            ),
            [],
        )

    def test_done_before_simulated_stop_fails_closed_without_convon(self):
        core = self.make_core(
            sensor_trigger_mode="detect-only", detected_payload="CONVOFF"
        )
        core.handle_message(
            core.export_topic,
            process_payload("export_start", "export", EXPORT_JOB),
            wall_time=100.0,
            monotonic_time=10.0,
        )
        core.handle_message(
            core.raw_sensor_topic,
            "CONVOFF",
            wall_time=101.0,
            monotonic_time=11.0,
        )
        self.assertEqual(
            core.handle_message(
                core.export_topic,
                process_payload("export_done", "export", EXPORT_JOB),
                wall_time=101.1,
                monotonic_time=11.1,
            ),
            [],
        )
        self.assertEqual(core.active, None)
        self.assertEqual(core.tick(wall_time=103.0, monotonic_time=20.0), [])

    def test_fault_after_stop_never_resumes_conveyor(self):
        core = self.make_core(
            sensor_trigger_mode="detect-only", detected_payload="CONVOFF"
        )
        core.handle_message(
            core.import_topic,
            process_payload("import_start", "import", IMPORT_JOB),
            wall_time=100.0,
            monotonic_time=10.0,
        )
        core.handle_message(
            core.raw_sensor_topic,
            "CONVOFF",
            wall_time=101.0,
            monotonic_time=11.0,
        )
        core.tick(wall_time=103.0, monotonic_time=12.5)
        self.assertEqual(
            core.handle_message(
                core.import_topic,
                process_payload("import_fault", "import", IMPORT_JOB),
                wall_time=103.0,
                monotonic_time=13.0,
            ),
            [],
        )
        self.assertEqual(core.active, None)

    def test_json_interlocks_remain_json_encoded(self):
        self.assertEqual(
            _encode_action_payload({"event": "export_ready"}),
            '{"event":"export_ready"}',
        )

    def test_malformed_cross_process_and_retained_start_are_ignored(self):
        core = self.make_core()
        self.assertEqual(core.handle_message(core.export_topic, "not-json"), [])
        self.assertEqual(
            core.handle_message(
                core.export_topic,
                process_payload("export_start", "import", IMPORT_JOB),
                wall_time=100.0,
            ),
            [],
        )
        self.assertEqual(
            core.handle_message(
                core.export_topic,
                process_payload("export_start", "export", EXPORT_JOB),
                retained=True,
                wall_time=100.0,
            ),
            [],
        )

    def test_spoofed_source_and_stale_start_are_ignored(self):
        core = self.make_core()
        spoofed = process_payload("export_start", "export", EXPORT_JOB).replace(
            '"source":"kr810_app"', '"source":"other"'
        )
        self.assertEqual(
            core.handle_message(core.export_topic, spoofed, wall_time=100.0), []
        )
        stale = process_payload("export_start", "export", EXPORT_JOB).replace(
            '"timestamp":100', '"timestamp":1'
        )
        self.assertEqual(
            core.handle_message(core.export_topic, stale, wall_time=100.0), []
        )

    def test_raw_and_normalized_sensor_topics_must_differ(self):
        with self.assertRaises(ValueError):
            PeripheralSimulationCore(
                raw_sensor_topic="esp32/sensor/status",
                sensor_interlock_topic="esp32/sensor/status",
            )

    def test_live_publication_requires_exact_operator_acknowledgement(self):
        with self.assertRaises(SystemExit) as raised:
            main(["--publish-interlocks"])
        self.assertIn("Refusing live interlock publication", str(raised.exception))

    def test_observe_test_job_is_created_only_inside_core(self):
        core = self.make_core()
        job_id, actions = _observe_test_start(
            core,
            "export",
            wall_time=100.0,
            monotonic_time=10.0,
        )
        self.assertTrue(job_id.startswith("EXP_"))
        self.assertEqual(core.active, {"process": "export", "job_id": job_id})
        self.assertEqual([action.payload["event"] for action in actions], ["export_ready"])

    def test_observe_test_job_cannot_publish_live_interlocks(self):
        with self.assertRaises(SystemExit) as raised:
            main(
                [
                    "--observe-test-process",
                    "export",
                    "--publish-interlocks",
                    "--confirm-live-interlock",
                    LIVE_CONFIRMATION,
                ]
            )
        self.assertIn("cannot be combined", str(raised.exception))

    def test_simulator_has_no_robot_command_dependencies(self):
        simulation_dir = Path(__file__).resolve().parents[1] / "kr810_gui" / "simulation"
        source = "\n".join(
            path.read_text(encoding="utf-8") for path in simulation_dir.glob("*.py")
        )
        for forbidden in (
            "rclpy",
            "kr_msgs",
            "MoveJoint",
            "MoveLinear",
            "warehouse/robot/command",
        ):
            self.assertNotIn(forbidden, source)


if __name__ == "__main__":
    unittest.main()
