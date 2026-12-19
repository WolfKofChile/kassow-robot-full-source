"""MQTT tab: broker address row and test send (offline backend / fake backend, no real broker)."""

import unittest
from unittest.mock import patch

from PySide6.QtWidgets import QApplication, QMessageBox

from kr810_gui.mqtt.flow_config import default_flow_config
from kr810_gui.ui.mqtt_panel import MqttPanel
from tests.test_offline_backend import OfflineBackendTestCase

ASK = "PySide6.QtWidgets.QMessageBox.question"


class OfflinePanelTests(OfflineBackendTestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt_app = QApplication.instance() or QApplication([])

    def setUp(self):
        super().setUp()
        self.panel = MqttPanel(self.backend)
        self.panel.render_status(self.status())

    def status(self, **kw):
        return {**self.backend._status_dict(), **kw}

    def test_quick_buttons_fill_route_payloads(self):
        p = self.panel
        p.quick_on_button.click()
        self.assertEqual((p.send_topic.text(), p.send_payload.text()), ("MASTER", "CONVON"))
        p.quick_off_button.click()
        self.assertEqual((p.send_topic.text(), p.send_payload.text()), ("MASTER", "CONVOFF"))

    def test_send_publishes_and_keeps_last_five(self):
        p = self.panel
        p.send_topic.setText("MASTER")
        for i in range(6):
            p.send_payload.setText(f"CODE{i}")
            p.send_button.click()
        lines = p.send_history.text().splitlines()
        self.assertEqual(len(lines), 5)
        self.assertIn("MASTER = CODE5", lines[0])
        self.assertIn("✓", lines[0])
        self.assertNotIn("CODE0", p.send_history.text())
        self.assertIn(b"CODE5", [m[3] for m in self.backend.broker.messages("MASTER")])

    def test_refused_send_shows_reason(self):
        p = self.panel
        p.send_topic.setText("a/+")
        p.send_payload.setText("X")
        p.send_button.click()
        self.assertIn("✗", p.send_history.text().splitlines()[0])

    def test_send_and_connect_lock_while_busy_and_unlock_after(self):
        p = self.panel
        p.render_status(self.status(mqtt_flow_active=True))
        for widget in (p.send_button, p.quick_on_button, p.send_topic, p.connect_button):
            self.assertFalse(widget.isEnabled())
        p.render_status(self.status())
        for widget in (p.send_button, p.quick_on_button, p.send_topic):
            self.assertTrue(widget.isEnabled())

    def test_broker_row_is_read_only_offline(self):
        p = self.panel
        self.assertTrue(p.broker_host.isReadOnly())
        self.assertTrue(p.broker_port.isReadOnly())
        self.assertTrue(p.connect_button.isHidden())


class FakeRos:
    def __init__(self):
        self.processes = None
        self.broker_calls = []

    def get_mqtt_flow_config(self):
        return default_flow_config()

    def set_remote_enabled(self, enabled):
        pass

    def set_mqtt_broker(self, host, port):
        self.broker_calls.append((host, port))
        return True, f"{host}:{port}"


class RealBackendPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt_app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.ros = FakeRos()
        self.panel = MqttPanel(self.ros)
        self.status = {"mqtt_connected": True, "mqtt_host": "10.60.227.155", "mqtt_port": 1883,
                       "process_state": "IDLE"}
        self.panel.render_status(self.status)

    def test_broker_fields_follow_status_until_edited(self):
        p = self.panel
        self.assertEqual((p.broker_host.text(), p.broker_port.text()), ("10.60.227.155", "1883"))
        self.assertFalse(p.broker_host.isReadOnly())
        p.broker_host.setText("10.0.0.9")
        p.broker_host.textEdited.emit("10.0.0.9")
        p.render_status({**self.status, "mqtt_host": "other"})
        self.assertEqual(p.broker_host.text(), "10.0.0.9")

    def test_connect_asks_then_calls_backend(self):
        p = self.panel
        p.broker_host.setText("10.0.0.9")
        p.broker_port.setText("1884")
        with patch(ASK, return_value=QMessageBox.No):
            p.connect_button.click()
        self.assertEqual(self.ros.broker_calls, [])
        with patch(ASK, return_value=QMessageBox.Yes):
            p.connect_button.click()
        self.assertEqual(self.ros.broker_calls, [("10.0.0.9", "1884")])
        self.assertIn("10.0.0.9:1884", p.broker_message.text())


if __name__ == "__main__":
    unittest.main()
