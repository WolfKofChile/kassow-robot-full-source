import ast
import unittest
from pathlib import Path


APP_CORE_PATH = Path(__file__).resolve().parents[1] / "kr810_gui" / "application" / "core.py"


def method_source(name):
    tree = ast.parse(APP_CORE_PATH.read_text(encoding="utf-8"), filename=str(APP_CORE_PATH))
    node_class = next(
        node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "RobotApplication"
    )
    method = next(node for node in node_class.body if isinstance(node, ast.FunctionDef) and node.name == name)
    return ast.unparse(method)


class MqttSafetyWiringTests(unittest.TestCase):
    def test_network_callback_forwards_retained_flag(self):
        source = method_source("_mqtt_on_message")
        self.assertIn("self._mqtt_raw_message", source)
        self.assertIn("bool(getattr(msg, 'retain', False))", source)

        source = method_source("_mqtt_raw_message")
        self.assertIn("parse_payload(raw_payload)", source)
        self.assertIn("retained=bool(retained)", source)

        source = method_source("_mqtt_handle_master_event")
        self.assertIn("self.mqtt_workflow.on_trigger(raw, bool(retained)", source)

    def test_process_publications_are_explicitly_non_retained(self):
        source = method_source("_mqtt_finish_robot_task")
        self.assertIn("retain=False", source)

    def test_legacy_json_interlock_chain_is_not_consumed_by_the_application(self):
        source = APP_CORE_PATH.read_text(encoding="utf-8")
        for legacy in ("validate_interlock_message", "MQTT_EXPORT_TOPIC", "MQTT_IMPORT_TOPIC"):
            self.assertNotIn(legacy, source)


if __name__ == "__main__":
    unittest.main()
