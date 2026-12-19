import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
FIRMWARE_DIR = ROOT / "firmware" / "esp32_sensor_raw"
FIRMWARE = FIRMWARE_DIR / "esp32_sensor_raw.ino"
CONFIG = FIRMWARE_DIR / "mqtt_config.h"
SECRETS_EXAMPLE = FIRMWARE_DIR / "secrets.example.h"


class Esp32FirmwareContractTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source = FIRMWARE.read_text(encoding="utf-8")
        cls.config = CONFIG.read_text(encoding="utf-8")
        cls.secrets_example = SECRETS_EXAMPLE.read_text(encoding="utf-8")

    def test_separates_credentials_from_source_controlled_configuration(self):
        self.assertIn('#include "secrets.h"', self.source)
        self.assertIn('#include "mqtt_config.h"', self.source)
        self.assertNotIn("YOUR_WIFI_PASSWORD", self.source)
        self.assertNotIn("YOUR_MQTT_PASSWORD", self.source)
        self.assertIn("WIFI_SSID", self.secrets_example)
        self.assertNotIn("10.60.227.155", self.secrets_example)
        self.assertNotIn("MQTT_USERNAME", self.secrets_example)

    def test_lab_broker_and_detect_only_route_are_configured(self):
        self.assertIn(
            'static const char MQTT_BROKER_HOST[] = "10.60.227.155";',
            self.config,
        )
        self.assertIn(
            "static const uint16_t MQTT_BROKER_PORT = 1883;",
            self.config,
        )
        self.assertIn('{true, "MASTER", "CONVOFF", false}', self.config)

    def test_boot_is_baseline_only_and_clear_rearms(self):
        self.assertIn("Boot establishes a baseline only", self.source)
        self.assertIn("detectionArmed = !sensorIsDetected(sensorState)", self.source)
        self.assertIn("detectionArmed = true", self.source)
        self.assertIn("pendingDetection = true", self.source)

    def test_detection_is_debounced_and_no_off_payload_is_published(self):
        self.assertIn("SENSOR_DEBOUNCE_MS", self.source)
        self.assertIn("nowMs - sensorCandidateSinceMs >= SENSOR_DEBOUNCE_MS", self.source)
        self.assertIn(
            "mqttClient.publish(route.topic, route.payload, route.retain)",
            self.source,
        )
        self.assertNotIn('mqttClient.publish(MQTT_TOPIC, "OFF"', self.source)
        self.assertNotIn('(sensorValue == LOW) ? "ON" : "OFF"', self.source)

    def test_reconnect_does_not_reset_delivery_state(self):
        self.assertNotIn("lastSensorValue = -1", self.source)
        self.assertNotIn("resetRoutePublicationState();\n    }\n    else", self.source)
        self.assertIn("if (!pendingDetection || !mqttClient.connected())", self.source)
        self.assertIn("if (!sensorIsDetected(stableSensorState))", self.source)

    def test_sensor_is_gpio27_active_high_with_pulldown(self):
        self.assertIn("static const uint8_t SENSOR_PIN = 27;", self.config)
        self.assertIn("static const int SENSOR_DETECTED_LEVEL = HIGH;", self.config)
        self.assertIn("SENSOR_PIN_MODE = INPUT_PULLDOWN;", self.config)
        self.assertIn("pinMode(SENSOR_PIN, SENSOR_PIN_MODE);", self.source)

    def test_anonymous_broker_without_credentials(self):
        self.assertIn("mqttClient.connect(clientId.c_str())", self.source)
        for removed in ("MQTT_USE_AUTH", "MQTT_USERNAME", "MQTT_PASSWORD"):
            self.assertNotIn(removed, self.source)
            self.assertNotIn(removed, self.config)

    def test_drives_no_outputs(self):
        self.assertNotIn("OUTPUT", self.source)
        self.assertNotIn("digitalWrite", self.source)
        self.assertNotIn("subscribe", self.source)

    def test_does_not_forge_application_or_plc_interlocks(self):
        for forbidden in (
            "export_start",
            "export_ready",
            "item_at_station",
            "conveyor_stopped",
            "warehouse/robot/command",
            "CONVON",
        ):
            self.assertNotIn(forbidden, self.source)


if __name__ == "__main__":
    unittest.main()
