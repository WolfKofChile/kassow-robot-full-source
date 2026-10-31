import unittest

from kr810_gui.mqtt.validation import validate_interlock_message, validate_job_id
from kr810_gui.settings.mqtt import (
    MQTT_CONVEYOR_TOPIC,
    MQTT_INTERLOCK_FUTURE_TOLERANCE_SEC,
    MQTT_INTERLOCK_MAX_AGE_SEC,
    MQTT_SENSOR_TOPIC,
)


NOW = 1_800_000_000.0
JOB = "EXP_20260815_120000"


def flow(state="WAIT_READY", **updates):
    value = {
        "active": True,
        "process": "export",
        "job_id": JOB,
        "state": state,
        "seen_interlocks": set(),
    }
    value.update(updates)
    return value


def payload(event="export_ready", **updates):
    value = {
        "event": event,
        "process": "export",
        "job_id": JOB,
        "source": "sensor_controller",
        "timestamp": NOW,
    }
    value.update(updates)
    return value


class MqttInterlockValidationTests(unittest.TestCase):
    def assert_rejected(self, result, text):
        self.assertFalse(result.accepted)
        self.assertIn(text, result.reason)

    def test_job_id_format_and_process_prefix(self):
        self.assertTrue(validate_job_id(JOB, "export"))
        self.assertFalse(validate_job_id(JOB, "import"))
        self.assertFalse(validate_job_id(""))
        self.assertFalse(validate_job_id("EXP_../../bad"))

    def test_accepts_only_exact_topic_event_process_job_and_state(self):
        result = validate_interlock_message(MQTT_SENSOR_TOPIC, payload(), flow(), now=NOW)
        self.assertTrue(result.accepted)
        self.assertEqual(result.fingerprint, (JOB, "export_ready"))

        self.assert_rejected(
            validate_interlock_message(MQTT_CONVEYOR_TOPIC, payload(), flow(), now=NOW),
            "topic",
        )
        self.assert_rejected(
            validate_interlock_message(
                MQTT_SENSOR_TOPIC, payload(event="item_at_station"), flow(), now=NOW
            ),
            "event",
        )
        self.assert_rejected(
            validate_interlock_message(
                MQTT_SENSOR_TOPIC, payload(process="import"), flow(), now=NOW
            ),
            "process",
        )
        self.assert_rejected(
            validate_interlock_message(
                MQTT_SENSOR_TOPIC,
                payload(job_id="EXP_20260815_120001"),
                flow(),
                now=NOW,
            ),
            "job_id",
        )
        self.assert_rejected(
            validate_interlock_message(
                MQTT_SENSOR_TOPIC, payload(), flow(state="WAIT_ITEM"), now=NOW
            ),
            "event",
        )

    def test_state_specific_interlocks(self):
        item = validate_interlock_message(
            MQTT_SENSOR_TOPIC,
            payload(event="item_at_station"),
            flow(state="WAIT_ITEM"),
            now=NOW,
        )
        self.assertTrue(item.accepted)

        stopped = validate_interlock_message(
            MQTT_CONVEYOR_TOPIC,
            payload(event="conveyor_stopped"),
            flow(state="WAIT_CONVEYOR_STOP"),
            now=NOW,
        )
        self.assertTrue(stopped.accepted)

    def test_rejects_malformed_stale_future_retained_and_duplicate_messages(self):
        malformed = payload()
        malformed.pop("job_id")
        self.assert_rejected(
            validate_interlock_message(MQTT_SENSOR_TOPIC, malformed, flow(), now=NOW),
            "missing required fields",
        )
        self.assert_rejected(
            validate_interlock_message(
                MQTT_SENSOR_TOPIC,
                payload(timestamp=NOW - MQTT_INTERLOCK_MAX_AGE_SEC - 1),
                flow(),
                now=NOW,
            ),
            "stale",
        )
        self.assert_rejected(
            validate_interlock_message(
                MQTT_SENSOR_TOPIC,
                payload(timestamp=NOW + MQTT_INTERLOCK_FUTURE_TOLERANCE_SEC + 1),
                flow(),
                now=NOW,
            ),
            "future",
        )
        self.assert_rejected(
            validate_interlock_message(
                MQTT_SENSOR_TOPIC, payload(), flow(), retained=True, now=NOW
            ),
            "retained",
        )
        self.assert_rejected(
            validate_interlock_message(
                MQTT_SENSOR_TOPIC,
                payload(),
                flow(seen_interlocks={(JOB, "export_ready")}),
                now=NOW,
            ),
            "duplicate",
        )

    def test_plain_text_and_legacy_aliases_cannot_release_interlocks(self):
        self.assert_rejected(
            validate_interlock_message(MQTT_SENSOR_TOPIC, {}, flow(), now=NOW),
            "missing required fields",
        )
        self.assert_rejected(
            validate_interlock_message(
                MQTT_CONVEYOR_TOPIC,
                payload(event="stop"),
                flow(state="WAIT_CONVEYOR_STOP"),
                now=NOW,
            ),
            "event",
        )


if __name__ == "__main__":
    unittest.main()
