import os
import unittest
from pathlib import Path

from kr810_gui import config
from kr810_gui.settings import kord, motion, mqtt, ros, runtime


class SettingsCompatibilityTests(unittest.TestCase):
    def test_motion_defaults_and_home_are_preserved(self):
        self.assertEqual(motion.DEFAULT_MOTION_RATE, 10)
        self.assertEqual(motion.DEFAULT_PHASE1_CARTESIAN_SPEED_MM_S, 20.0)
        self.assertEqual(motion.MAX_PHASE1_CARTESIAN_SPEED_MM_S, 100.0)
        self.assertEqual(
            motion.HOME_JOINTS_DEG,
            [0.0, 0.0, 0.0, 90.0, 0.0, 90.0, 0.0],
        )

    def test_ros_and_kord_defaults_are_preserved(self):
        self.assertEqual(ros.SYSTEM_STATE_TOPIC, "/kr/system/state")
        self.assertEqual(ros.JOINT_STATE_TOPIC, "/joint_states")
        self.assertEqual(ros.MOVE_JOINT_SERVICE, "/kr/motion/move_joint")
        self.assertEqual(ros.MOVE_LINEAR_SERVICE, "/kr/motion/move_linear")
        self.assertEqual(kord.KORD_ROBOT_IP, os.getenv("KR810_KORD_ROBOT_IP", "192.168.38.1"))
        self.assertEqual(kord.KORD_ROBOT_PORT, int(os.getenv("KR810_KORD_ROBOT_PORT", "7582")))
        self.assertEqual(kord.KORD_SESSION_ID, int(os.getenv("KR810_KORD_SESSION_ID", "1")))

    def test_mqtt_defaults_are_preserved(self):
        self.assertEqual(mqtt.MQTT_HOST, os.getenv("KR810_MQTT_HOST", "localhost"))
        self.assertEqual(mqtt.MQTT_PORT, int(os.getenv("KR810_MQTT_PORT", "1883")))
        self.assertEqual(
            mqtt.MQTT_EXPORT_TOPIC,
            os.getenv("KR810_MQTT_EXPORT_TOPIC", "kr810/process/export"),
        )
        self.assertEqual(
            mqtt.MQTT_IMPORT_TOPIC,
            os.getenv("KR810_MQTT_IMPORT_TOPIC", "kr810/process/import"),
        )
        self.assertEqual(
            mqtt.MQTT_SENSOR_TOPIC,
            os.getenv("KR810_MQTT_SENSOR_TOPIC", "esp32/sensor/status"),
        )
        self.assertEqual(
            mqtt.MQTT_CONVEYOR_TOPIC,
            os.getenv("KR810_MQTT_CONVEYOR_TOPIC", "plc/conveyor/status"),
        )

    def test_runtime_path_and_compatibility_exports_are_preserved(self):
        expected = Path(
            os.getenv(
                "KR810_PHASE1_POINTS_PATH",
                str(Path.home() / ".config" / "kr810_control" / "phase1_points.json"),
            )
        ).expanduser()
        self.assertEqual(runtime.PHASE1_POINTS_PATH, expected)
        self.assertEqual(config.HOME_JOINTS_DEG, motion.HOME_JOINTS_DEG)
        self.assertEqual(config.MQTT_EXPORT_TOPIC, mqtt.MQTT_EXPORT_TOPIC)


if __name__ == "__main__":
    unittest.main()
