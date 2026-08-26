# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Optional MQTT telemetry publisher with dependency-free dry run."""

from dataclasses import dataclass
import json
import time


@dataclass(frozen=True)
class MQTTConfig:
    """Configure MQTT connection and topic naming."""

    host: str | None = None
    port: int = 1883
    client_id: str = 'marine-simulator'
    vessel_id: str = 'vessel_1'
    topic_prefix: str = 'marine'
    keepalive_s: int = 30
    qos: int = 0
    retain: bool = False
    dry_run: bool = False


class MQTTPublisher:
    """Publish telemetry while keeping MQTT an optional dependency."""

    def __init__(self, config=None):
        """Create an MQTT publisher from optional configuration."""
        self.config = config or MQTTConfig()
        if not isinstance(self.config, MQTTConfig):
            raise TypeError('config must be MQTTConfig')
        self.messages = []
        self._client = None
        self._connected = False

    def connect(self):
        """Connect to MQTT, or remain offline when not configured."""
        if self.config.dry_run or not self.config.host:
            return
        try:
            import paho.mqtt.client as mqtt
        except ModuleNotFoundError:
            self.publish_status(
                'paho-mqtt is unavailable; using offline recording.',
                level='warning',
            )
            return

        self._client = mqtt.Client(client_id=self.config.client_id)
        self._client.connect(
            self.config.host,
            self.config.port,
            self.config.keepalive_s,
        )
        self._client.loop_start()
        self._connected = True

    def close(self):
        """Disconnect the optional MQTT client."""
        if self._client is not None and self._connected:
            self._client.loop_stop()
            self._client.disconnect()
        self._connected = False
        self._client = None

    def publish(self, suffix, payload):
        """Record and optionally publish one MQTT payload."""
        topic = (
            f'{self.config.topic_prefix}/'
            f'{self.config.vessel_id}/{suffix}'
        )
        self.messages.append((topic, payload))
        if self._client is None or not self._connected:
            return
        self._client.publish(
            topic,
            json.dumps(
                payload,
                ensure_ascii=False,
                separators=(',', ':'),
            ),
            qos=self.config.qos,
            retain=self.config.retain,
        )

    def publish_state(self, payload):
        """Publish vessel state telemetry."""
        self.publish('state', payload)

    def publish_control(self, payload):
        """Publish control telemetry."""
        self.publish('control', payload)

    def publish_status(self, message, level='info'):
        """Publish status telemetry."""
        self.publish(
            'status',
            {
                'level': level,
                'message': message,
                'timestamp': time.time(),
            },
        )
