import ast
import json
import unittest
from pathlib import Path

from kr810_gui.mqtt.transport import MqttTransport


class PublishInfo:
    def __init__(self, rc=0):
        self.rc = rc


class FakeMessage:
    def __init__(self, topic, payload, retain=False):
        self.topic = topic
        self.payload = payload
        self.retain = retain


class FakeClient:
    def __init__(self):
        self.on_connect = None
        self.on_disconnect = None
        self.on_message = None
        self.credentials = None
        self.connect_args = None
        self.loop_started = False
        self.loop_stopped = False
        self.disconnected = False
        self.subscriptions = []
        self.publications = []
        self.publish_rc = 0

    def username_pw_set(self, username, password):
        self.credentials = (username, password)

    def connect_async(self, host, port, keepalive):
        self.connect_args = (host, port, keepalive)

    def loop_start(self):
        self.loop_started = True

    def loop_stop(self):
        self.loop_stopped = True

    def disconnect(self):
        self.disconnected = True

    def subscribe(self, topic, qos):
        self.subscriptions.append((topic, qos))

    def publish(self, topic, payload, qos, retain):
        self.publications.append((topic, payload, qos, retain))
        return PublishInfo(self.publish_rc)


class MqttTransportTests(unittest.TestCase):
    def setUp(self):
        self.client = FakeClient()
        self.connections = []
        self.messages = []
        self.transport = MqttTransport(
            host="broker.example",
            port=1884,
            username="operator",
            password="<REDACTED>",
            qos=1,
            keepalive=60,
            subscriptions=("topic/a", "topic/b"),
            client_factory=lambda: self.client,
        )
        self.transport.set_callbacks(
            on_connect=lambda rc: self.connections.append(("connect", rc)),
            on_disconnect=lambda rc: self.connections.append(("disconnect", rc)),
            on_message=lambda topic, payload, retained: self.messages.append(
                (topic, payload, retained)
            ),
        )

    def test_start_configures_credentials_async_connection_and_loop(self):
        self.assertTrue(self.transport.start())
        self.assertEqual(self.client.credentials, ("operator", "<REDACTED>"))
        self.assertEqual(self.client.connect_args, ("broker.example", 1884, 60))
        self.assertTrue(self.client.loop_started)
        self.assertIs(self.transport.client, self.client)

    def test_connect_subscribes_and_reports_connection(self):
        self.transport.start()
        self.client.on_connect(self.client, None, {}, 0)
        self.assertTrue(self.transport.connected)
        self.assertEqual(self.client.subscriptions, [("topic/a", 1), ("topic/b", 1)])
        self.assertEqual(self.connections, [("connect", 0)])

        self.client.on_disconnect(self.client, None, 7)
        self.assertFalse(self.transport.connected)
        self.assertEqual(self.connections[-1], ("disconnect", 7))

    def test_raw_message_callback_preserves_topic_payload_and_retain(self):
        self.transport.start()
        message = FakeMessage("topic/a", b'{"event":"ready"}', retain=True)
        self.client.on_message(self.client, None, message)
        self.assertEqual(self.messages, [("topic/a", message.payload, True)])

    def test_publish_preserves_qos_retain_and_json_encoding(self):
        self.transport.start()
        self.assertTrue(
            self.transport.publish(
                "topic/out",
                {"event": "done"},
                qos=2,
                retain=False,
            )
        )
        topic, body, qos, retain = self.client.publications[-1]
        self.assertEqual(topic, "topic/out")
        self.assertEqual(json.loads(body), {"event": "done"})
        self.assertEqual((qos, retain), (2, False))

        self.client.publish_rc = 1
        self.assertFalse(self.transport.publish("topic/out", "payload", retain=False))

    def test_stop_ends_loop_and_disconnects_without_network(self):
        self.transport.start()
        self.transport.stop()
        self.assertTrue(self.client.loop_stopped)
        self.assertTrue(self.client.disconnected)
        self.assertIsNone(self.transport.client)

    def test_start_failure_is_reported_without_raising(self):
        def fail():
            raise RuntimeError("client unavailable")

        transport = MqttTransport(client_factory=fail)
        self.assertFalse(transport.start())
        self.assertIn("client unavailable", transport.last_error)
        self.assertIsNone(transport.client)

    def test_transport_has_no_protocol_workflow_or_robot_dependencies(self):
        path = Path(__file__).resolve().parents[1] / "kr810_gui" / "mqtt" / "transport.py"
        source = path.read_text(encoding="utf-8")
        tree = ast.parse(source, filename=str(path))
        imports = {
            node.module
            for node in ast.walk(tree)
            if isinstance(node, ast.ImportFrom) and node.module
        }
        self.assertNotIn("protocol", imports)
        self.assertNotIn("validation", imports)
        self.assertNotIn("ros_node", imports)
        for forbidden in ("WAIT_", "MoveJoint", "MoveLinear", "KORD", "HOME", "gripper"):
            self.assertNotIn(forbidden, source)


if __name__ == "__main__":
    unittest.main()
