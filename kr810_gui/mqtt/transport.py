"""Paho MQTT network transport with no workflow or robot knowledge."""

import json

try:  # Paho is required on the lab machine; offline tools run without it.
    import paho.mqtt.client as mqtt
except ImportError:  # pragma: no cover - depends on the installed packages
    mqtt = None

MQTT_ERR_SUCCESS = 0 if mqtt is None else mqtt.MQTT_ERR_SUCCESS

from ..settings.mqtt import (
    MQTT_HOST,
    MQTT_PASSWORD,
    MQTT_PORT,
    MQTT_QOS,
    MQTT_USERNAME,
)


class MqttTransport:
    """Own the Paho client lifecycle and expose raw transport callbacks."""

    def __init__(
        self,
        *,
        host=MQTT_HOST,
        port=MQTT_PORT,
        username=MQTT_USERNAME,
        password=MQTT_PASSWORD,
        qos=MQTT_QOS,
        keepalive=60,
        subscriptions=(),
        client_factory=None,
    ):
        self.host = str(host)
        self.port = int(port)
        self.username = str(username)
        self.password = str(password)
        self.qos = int(qos)
        self.keepalive = int(keepalive)
        self.subscriptions = tuple(str(topic) for topic in subscriptions)
        self._client_factory = client_factory
        self._client = None
        self._connect_callback = None
        self._disconnect_callback = None
        self._message_callback = None
        self.connected = False
        self.last_error = ""

    @property
    def client(self):
        """Compatibility access to the owned Paho client."""
        return self._client

    def set_callbacks(self, *, on_connect=None, on_disconnect=None, on_message=None):
        self._connect_callback = on_connect
        self._disconnect_callback = on_disconnect
        self._message_callback = on_message

    def _create_client(self):
        if self._client_factory is not None:
            return self._client_factory()
        if mqtt is None:
            raise RuntimeError("paho-mqtt is not installed")
        try:
            return mqtt.Client(mqtt.CallbackAPIVersion.VERSION1)
        except Exception:
            return mqtt.Client()

    def start(self):
        try:
            client = self._create_client()
            if self.username:
                client.username_pw_set(self.username, self.password or None)
            client.on_connect = self._on_connect
            client.on_disconnect = self._on_disconnect
            client.on_message = self._on_message
            client.connect_async(self.host, self.port, self.keepalive)
            client.loop_start()
            self._client = client
            self.last_error = ""
            return True
        except Exception as exc:
            self._client = None
            self.connected = False
            self.last_error = f"{type(exc).__name__}: {exc}"
            return False

    def _on_connect(self, client, userdata, flags, rc):
        self.connected = rc == 0
        if self.connected:
            for topic in self.subscriptions:
                client.subscribe(topic, qos=self.qos)
        if callable(self._connect_callback):
            self._connect_callback(rc)

    def _on_disconnect(self, client, userdata, rc):
        self.connected = False
        if callable(self._disconnect_callback):
            self._disconnect_callback(rc)

    def _on_message(self, client, userdata, message):
        if callable(self._message_callback):
            self._message_callback(
                str(message.topic),
                message.payload,
                bool(getattr(message, "retain", False)),
            )

    def set_subscriptions(self, subscriptions):
        """Replace the subscribed topic set; applied now if connected and on reconnect."""
        new_topics = tuple(dict.fromkeys(str(topic) for topic in subscriptions))
        old_topics = self.subscriptions
        self.subscriptions = new_topics
        client = self._client
        if client is None or not self.connected:
            return True
        try:
            for topic in old_topics:
                if topic not in new_topics:
                    client.unsubscribe(topic)
            for topic in new_topics:
                if topic not in old_topics:
                    client.subscribe(topic, qos=self.qos)
            self.last_error = ""
            return True
        except Exception as exc:
            self.last_error = f"{type(exc).__name__}: {exc}"
            return False

    def publish(self, topic, payload, *, qos=None, retain=False):
        if self._client is None:
            return False
        try:
            body = payload if isinstance(payload, (str, bytes)) else json.dumps(payload)
            info = self._client.publish(
                str(topic),
                body,
                qos=self.qos if qos is None else int(qos),
                retain=bool(retain),
            )
            self.last_error = ""
            return getattr(info, "rc", MQTT_ERR_SUCCESS) == MQTT_ERR_SUCCESS
        except Exception as exc:
            self.last_error = f"{type(exc).__name__}: {exc}"
            return False

    def stop(self):
        client = self._client
        self._client = None
        self.connected = False
        if client is None:
            return
        try:
            client.loop_stop()
        finally:
            client.disconnect()
