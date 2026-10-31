import unittest

from kr810_gui.mqtt.protocol import (
    build_payload,
    event_for_process,
    extract_event,
    normalize_event,
    parse_payload,
    process_topic,
)
from kr810_gui.settings.mqtt import MQTT_EXPORT_TOPIC, MQTT_IMPORT_TOPIC


class MqttProtocolTests(unittest.TestCase):
    def test_process_topics_and_events_are_centralized(self):
        self.assertEqual(process_topic("export"), MQTT_EXPORT_TOPIC)
        self.assertEqual(process_topic("import"), MQTT_IMPORT_TOPIC)
        self.assertEqual(event_for_process("export", "start"), "export_start")
        self.assertEqual(event_for_process("import", "ready"), "import_ready")
        self.assertEqual(event_for_process("export", "done"), "export_done")
        with self.assertRaises(ValueError):
            process_topic("unknown")
        with self.assertRaises(ValueError):
            event_for_process("export", "unknown")

    def test_payload_contract_has_required_center_fields(self):
        payload = build_payload(
            "export_start",
            "export",
            "EXP_20260815_120000",
            timestamp=123.5,
            extra={"detail": "test"},
        )
        self.assertEqual(
            payload,
            {
                "event": "export_start",
                "process": "export",
                "job_id": "EXP_20260815_120000",
                "source": "kr810_app",
                "timestamp": 123.5,
                "detail": "test",
            },
        )
        with self.assertRaises(ValueError):
            build_payload(
                "export_start",
                "export",
                "EXP_20260815_120000",
                extra={"job_id": "EXP_20260815_999999"},
            )

    def test_current_legacy_normalization_and_extraction_are_preserved(self):
        self.assertEqual(normalize_event(" Conveyor-Stop "), "conveyor_stopped")
        self.assertEqual(extract_event("ignored", {"status": "item_detected"}), "item_at_station")
        self.assertEqual(extract_event("export-ready", {}), "export_ready")

    def test_parse_payload_accepts_json_objects_and_preserves_plain_text(self):
        raw, payload = parse_payload(b'{"event":"export_ready","job_id":"EXP_1"}')
        self.assertEqual(raw, '{"event":"export_ready","job_id":"EXP_1"}')
        self.assertEqual(payload["event"], "export_ready")

        raw, payload = parse_payload(b"item_at_station")
        self.assertEqual(raw, "item_at_station")
        self.assertEqual(payload, {})

        raw, payload = parse_payload(b"\xff")
        self.assertEqual((raw, payload), ("", {}))


if __name__ == "__main__":
    unittest.main()
