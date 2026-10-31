import ast
import unittest
from pathlib import Path


ROS_NODE_PATH = Path(__file__).resolve().parents[1] / "kr810_gui" / "ros_node.py"


def method_source(name):
    tree = ast.parse(ROS_NODE_PATH.read_text(encoding="utf-8"), filename=str(ROS_NODE_PATH))
    node_class = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "RosNode")
    method = next(node for node in node_class.body if isinstance(node, ast.FunctionDef) and node.name == name)
    return ast.unparse(method)


class MqttSafetyWiringTests(unittest.TestCase):
    def test_network_callback_forwards_retained_flag_to_strict_validator_path(self):
        source = method_source("_mqtt_on_message")
        self.assertIn("self._mqtt_raw_message", source)
        self.assertIn("bool(getattr(msg, 'retain', False))", source)

        source = method_source("_mqtt_raw_message")
        self.assertIn("parse_payload(raw_payload)", source)
        self.assertIn("retained=bool(retained)", source)

        source = method_source("_mqtt_handle_process_event")
        self.assertIn("validate_interlock_message", source)
        self.assertIn("seen_interlocks", source)

    def test_process_publications_are_explicitly_non_retained(self):
        source = method_source("_mqtt_emit_process_event")
        self.assertIn("retain=False", source)

        source = method_source("_mqtt_finish_robot_task")
        self.assertIn("retain=False", source)


if __name__ == "__main__":
    unittest.main()
