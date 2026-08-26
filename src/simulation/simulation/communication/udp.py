# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Low-latency JSON telemetry over UDP for HIL and external tools."""

from dataclasses import dataclass
import json
import socket
import time


@dataclass(frozen=True)
class UDPConfig:
    """Configure one UDP telemetry destination."""

    enabled: bool = False
    host: str = '127.0.0.1'
    port: int = 9000
    vessel_id: str = 'vessel_1'
    topic_prefix: str = 'marine'
    dry_run: bool = False

    def __post_init__(self):
        """Validate UDP destination settings."""
        if not self.host:
            raise ValueError('host must not be empty')
        if not 1 <= int(self.port) <= 65535:
            raise ValueError('port must be in [1, 65535]')
        if not self.vessel_id:
            raise ValueError('vessel_id must not be empty')
        if not self.topic_prefix:
            raise ValueError('topic_prefix must not be empty')


class UDPJsonPublisher:
    """Publish UTF-8 JSON telemetry datagrams."""

    def __init__(self, config=None):
        """Create a UDP publisher from optional configuration."""
        self.config = config or UDPConfig()
        if not isinstance(self.config, UDPConfig):
            raise TypeError('config must be UDPConfig')
        self.messages = []
        self._socket = None

    def connect(self):
        """Open the UDP socket when network output is enabled."""
        if not self.config.enabled or self.config.dry_run:
            return
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def close(self):
        """Close the UDP socket."""
        if self._socket is not None:
            self._socket.close()
            self._socket = None

    def publish(self, suffix, payload):
        """Record and optionally transmit one telemetry message."""
        topic = (
            f'{self.config.topic_prefix}/'
            f'{self.config.vessel_id}/{suffix}'
        )
        self.messages.append((topic, payload))
        if self._socket is None or self.config.dry_run:
            return

        packet = {
            'topic': topic,
            'payload': payload,
            'timestamp': time.time(),
        }
        data = json.dumps(
            packet,
            ensure_ascii=False,
            separators=(',', ':'),
        ).encode('utf-8')
        self._socket.sendto(
            data,
            (self.config.host, self.config.port),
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
