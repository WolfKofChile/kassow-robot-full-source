"""Operator-selectable MQTT broker address (host/port).

Pure tests: no broker connection, no publication, no robot motion. Persistence
uses temporary files only.
"""

import json
import tempfile
import unittest
from pathlib import Path

from kr810_gui.mqtt.broker_config import MqttBrokerConfigError, validate_broker
from kr810_gui.mqtt.transport import MqttTransport
from kr810_gui.runtime.mqtt_broker_config import MqttBrokerRepository


class BrokerValidationTests(unittest.TestCase):
    def test_valid_ipv4_and_hostname(self):
        self.assertEqual(validate_broker(" 10.60.227.155 ", "1883"), ("10.60.227.155", 1883))
        self.assertEqual(validate_broker("broker.lab", 8883), ("broker.lab", 8883))

    def test_invalid_hosts_and_ports_are_rejected(self):
        for host, port in [
            ("", 1883),
            ("10.60 .1.1", 1883),
            ("mqtt://10.0.0.1", 1883),
            ("-a.b", 1883),
            ("a.b.", 1883),
            ("a" * 254, 1883),
            ("10.0.0.1", 0),
            ("10.0.0.1", 65536),
            ("10.0.0.1", "abc"),
            ("10.0.0.1", ""),
            ("10.0.0.1", True),
            ("10.0.0.1", "²"),
        ]:
            with self.subTest(host=host, port=port):
                with self.assertRaises(MqttBrokerConfigError):
                    validate_broker(host, port)


class BrokerRepositoryTests(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.path = Path(self._tmp.name) / "mqtt_broker.json"
        self.repo = MqttBrokerRepository(self.path)

    def tearDown(self):
        self._tmp.cleanup()

    def test_missing_file_returns_defaults(self):
        self.assertEqual(self.repo.load("localhost", 1883), ("localhost", 1883))
        self.assertEqual(self.repo.last_error, "")

    def test_save_then_load_round_trip(self):
        self.assertEqual(self.repo.save("10.60.227.155", "1883"), ("10.60.227.155", 1883))
        self.assertEqual(json.loads(self.path.read_text()), {"host": "10.60.227.155", "port": 1883})
        self.assertEqual(self.repo.load("x", 1), ("10.60.227.155", 1883))

    def test_corrupt_file_falls_back_with_notice(self):
        for content in ("{bad", json.dumps({"host": "", "port": 1}), json.dumps([1, 2])):
            with self.subTest(content=content):
                self.path.write_text(content)
                self.assertEqual(self.repo.load("localhost", 1883), ("localhost", 1883))
                self.assertIn("using", self.repo.last_error)

    def test_undecodable_or_odd_file_falls_back(self):
        for raw in (b"\xff\xfe\x00garbage", json.dumps({"host": "10.0.0.1", "port": "²"}).encode()):
            with self.subTest(raw=raw):
                self.path.write_bytes(raw)
                self.assertEqual(self.repo.load("localhost", 1883), ("localhost", 1883))
                self.assertIn("using", self.repo.last_error)

    def test_save_refuses_invalid_and_keeps_old_file(self):
        self.repo.save("10.0.0.1", 1883)
        with self.assertRaises(MqttBrokerConfigError):
            self.repo.save("bad host", 1883)
        self.assertEqual(self.repo.load("x", 1), ("10.0.0.1", 1883))


class SandboxTests(unittest.TestCase):
    def test_offline_sandbox_redirects_the_broker_file(self):
        from kr810_gui.offline.sandbox import SANDBOX_ENV

        self.assertEqual(SANDBOX_ENV["KR810_MQTT_BROKER_CONFIG_PATH"], "mqtt_broker.json")


class FakePahoClient:
    def __init__(self):
        self.connect_args = None
        self.calls = []

    def username_pw_set(self, username, password):
        self.calls.append("auth")

    def connect_async(self, host, port, keepalive):
        self.connect_args = (host, port, keepalive)

    def loop_start(self):
        self.calls.append("loop_start")

    def loop_stop(self):
        self.calls.append("loop_stop")

    def disconnect(self):
        self.calls.append("disconnect")


class TransportReconfigureTests(unittest.TestCase):
    def test_reconfigure_restarts_client_on_new_address(self):
        clients = []

        def factory():
            clients.append(FakePahoClient())
            return clients[-1]

        transport = MqttTransport(host="a", port=1, client_factory=factory, subscriptions=("MASTER",))
        self.assertTrue(transport.start())
        transport.connected = True
        self.assertTrue(transport.reconfigure("10.60.227.155", 1883))
        transport._retiring.join(2.0)
        self.assertEqual(clients[0].calls[-2:], ["loop_stop", "disconnect"])
        self.assertEqual(clients[1].connect_args, ("10.60.227.155", 1883, 60))
        self.assertIs(transport.client, clients[1])
        self.assertEqual((transport.host, transport.port), ("10.60.227.155", 1883))
        self.assertFalse(transport.connected)
        self.assertEqual(transport.subscriptions, ("MASTER",))

    def test_reconfigure_does_not_wait_for_a_stuck_old_client(self):
        import threading
        import time as _time

        release = threading.Event()
        clients = []

        class StuckClient(FakePahoClient):
            def loop_stop(self):
                release.wait(5.0)          # old client stuck connecting to an unreachable IP
                super().loop_stop()

        def factory():
            clients.append(StuckClient() if not clients else FakePahoClient())
            return clients[-1]

        transport = MqttTransport(host="10.9.9.9", port=1883, client_factory=factory)
        transport.start()
        started = _time.monotonic()
        self.assertTrue(transport.reconfigure("10.60.227.155", 1883))
        self.assertLess(_time.monotonic() - started, 0.5)
        self.assertEqual(clients[1].connect_args, ("10.60.227.155", 1883, 60))
        release.set()

    def test_callbacks_of_the_old_client_are_ignored(self):
        clients = []

        def factory():
            clients.append(FakePahoClient())
            return clients[-1]

        events = []
        transport = MqttTransport(host="a", port=1, client_factory=factory)
        transport.set_callbacks(on_connect=lambda rc: events.append(("c", rc)),
                                on_disconnect=lambda rc: events.append(("d", rc)))
        transport.start()
        transport.reconfigure("b", 2)
        old, new = clients
        transport._on_connect(new, None, {}, 0)
        transport._on_disconnect(old, None, 0)       # late disconnect of the old client
        transport._on_connect(old, None, {}, 0)      # late connect of the old client
        self.assertTrue(transport.connected)
        self.assertEqual(events, [("c", 0)])


if __name__ == "__main__":
    unittest.main()
