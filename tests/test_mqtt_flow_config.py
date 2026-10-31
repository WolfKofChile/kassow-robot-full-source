"""Operator-selectable MQTT trigger/completion route.

Pure tests: no broker connection, no publication, no robot motion. Persistence
uses temporary files only.
"""

import ast
import json
import tempfile
import unittest
from pathlib import Path

from kr810_gui.mqtt.flow_config import (
    MqttFlowConfig,
    MqttFlowConfigError,
    default_flow_config,
    validate_flow_config,
)
from kr810_gui.mqtt.transport import MqttTransport
from kr810_gui.runtime.mqtt_flow_config import MqttFlowConfigRepository

APP_CORE_PATH = Path(__file__).resolve().parents[1] / "kr810_gui" / "application" / "core.py"
WORKFLOW_PATH = Path(__file__).resolve().parents[1] / "kr810_gui" / "application" / "mqtt_workflow.py"


def route(**overrides):
    data = {
        "trigger_topic": "MASTER",
        "trigger_payload": "CONVOFF",
        "done_topic": "MASTER",
        "done_payload": "CONVON",
    }
    data.update(overrides)
    return data


def method_source(name):
    tree = ast.parse(APP_CORE_PATH.read_text(encoding="utf-8"))
    node_class = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "RobotApplication")
    method = next(n for n in node_class.body if isinstance(n, ast.FunctionDef) and n.name == name)
    return ast.unparse(method)


class FlowConfigValidationTests(unittest.TestCase):
    def test_default_is_lab_standard_master_route(self):
        config = default_flow_config()
        self.assertEqual(config.trigger_topic, "MASTER")
        self.assertEqual(config.trigger_payload, "CONVOFF")
        self.assertEqual(config.done_topic, "MASTER")
        self.assertEqual(config.done_payload, "CONVON")

    def test_custom_route_is_accepted_and_trimmed(self):
        config = validate_flow_config(
            route(trigger_topic=" line2/sensor ", trigger_payload=" START ",
                  done_topic="line2/conveyor", done_payload="RESUME")
        )
        self.assertEqual(config.trigger_topic, "line2/sensor")
        self.assertEqual(config.trigger_payload, "START")
        self.assertTrue(config.trigger_matches(b" start \n"))
        self.assertFalse(config.trigger_matches("RESUME"))

    def test_completion_that_would_retrigger_robot_is_rejected(self):
        with self.assertRaises(MqttFlowConfigError):
            validate_flow_config(route(done_payload="convoff"))

    def test_same_payload_on_different_topics_is_allowed(self):
        config = validate_flow_config(route(done_topic="OTHER", done_payload="CONVOFF"))
        self.assertEqual(config.done_topic, "OTHER")

    def test_unsafe_topics_and_payloads_are_rejected(self):
        bad = (
            route(trigger_topic=""),
            route(trigger_topic="line/#"),
            route(done_topic="line/+/x"),
            route(trigger_topic="$SYS/broker"),
            route(trigger_topic="has space"),
            route(trigger_topic="warehouse/robot/command"),
            route(done_topic="warehouse/robot/status"),
            route(trigger_payload=""),
            route(done_payload="two\nlines"),
            route(trigger_payload="x" * 500),
        )
        for data in bad:
            with self.subTest(data=data), self.assertRaises(MqttFlowConfigError):
                validate_flow_config(data)

    def test_missing_fields_are_rejected(self):
        with self.assertRaises(MqttFlowConfigError):
            validate_flow_config({"trigger_topic": "MASTER"})


class FlowConfigRepositoryTests(unittest.TestCase):
    def test_missing_file_returns_defaults(self):
        with tempfile.TemporaryDirectory() as tmp:
            repo = MqttFlowConfigRepository(Path(tmp) / "mqtt_flow.json")
            self.assertEqual(repo.load(), default_flow_config())
            self.assertEqual(repo.last_error, "")

    def test_save_then_load_round_trip(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "sub" / "mqtt_flow.json"
            repo = MqttFlowConfigRepository(path)
            repo.save(route(trigger_topic="cell/in", done_topic="cell/out"))
            self.assertEqual(json.loads(path.read_text())["trigger_topic"], "cell/in")
            loaded = repo.load()
            self.assertIsInstance(loaded, MqttFlowConfig)
            self.assertEqual(loaded.done_topic, "cell/out")

    def test_save_refuses_invalid_route(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "mqtt_flow.json"
            with self.assertRaises(MqttFlowConfigError):
                MqttFlowConfigRepository(path).save(route(done_payload="CONVOFF"))
            self.assertFalse(path.exists())

    def test_invalid_file_falls_back_to_defaults_with_notice(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "mqtt_flow.json"
            path.write_text(json.dumps(route(trigger_topic="a/#")))
            repo = MqttFlowConfigRepository(path)
            self.assertEqual(repo.load(), default_flow_config())
            self.assertIn("using defaults", repo.last_error)


class FakeClient:
    def __init__(self):
        self.subscribed = []
        self.unsubscribed = []

    def subscribe(self, topic, qos):
        self.subscribed.append(topic)

    def unsubscribe(self, topic):
        self.unsubscribed.append(topic)


class TransportResubscribeTests(unittest.TestCase):
    def test_set_subscriptions_swaps_topics_when_connected(self):
        transport = MqttTransport(subscriptions=("cmd", "MASTER"))
        transport._client = FakeClient()
        transport.connected = True
        self.assertTrue(transport.set_subscriptions(("cmd", "line2/in")))
        self.assertEqual(transport._client.unsubscribed, ["MASTER"])
        self.assertEqual(transport._client.subscribed, ["line2/in"])
        self.assertEqual(transport.subscriptions, ("cmd", "line2/in"))

    def test_set_subscriptions_offline_only_updates_reconnect_list(self):
        transport = MqttTransport(subscriptions=("cmd", "MASTER"))
        self.assertTrue(transport.set_subscriptions(("cmd", "x")))
        self.assertEqual(transport.subscriptions, ("cmd", "x"))


class RosNodeRouteWiringTests(unittest.TestCase):
    def test_trigger_and_completion_use_the_configured_route(self):
        source = method_source("_mqtt_handle_master_event")
        self.assertIn("self.mqtt_workflow.on_trigger(raw, bool(retained), self.mqtt_flow_config)", source)
        workflow = WORKFLOW_PATH.read_text(encoding="utf-8")
        self.assertIn("route.trigger_matches(raw_payload)", workflow)
        self.assertIn("if retained:", workflow)
        source = method_source("_mqtt_finish_robot_task")
        self.assertIn("route.done_topic", source)
        self.assertIn("route.done_payload", source)
        self.assertIn("retain=False", source)
        source = method_source("_mqtt_raw_message")
        self.assertIn("self.mqtt_flow_config.trigger_topic", source)

    def test_route_change_is_refused_while_process_or_task_active(self):
        source = method_source("set_mqtt_flow_config")
        self.assertIn("flow_active", source)
        self.assertIn("_task_thread_active()", source)
        self.assertIn("validate_flow_config(data)", source)
        self.assertIn("set_subscriptions", source)

    def test_armed_process_snapshots_route(self):
        source = method_source("start_mqtt_pick_place_process")
        self.assertIn("route = self.mqtt_flow_config", source)
        self.assertIn("self.mqtt_workflow.arm(", source)


if __name__ == "__main__":
    unittest.main()
