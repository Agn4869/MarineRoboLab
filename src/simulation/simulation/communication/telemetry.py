# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Common telemetry publisher interface and transport composition."""

from typing import Any, Protocol


class TelemetryPublisher(Protocol):
    """Define the transport-independent telemetry boundary."""

    messages: list[tuple[str, dict[str, Any]]]

    def connect(self):
        """Open optional network resources."""

    def close(self):
        """Close optional network resources."""

    def publish(self, suffix, payload):
        """Publish one telemetry payload."""

    def publish_state(self, payload):
        """Publish vessel state telemetry."""

    def publish_control(self, payload):
        """Publish control telemetry."""

    def publish_status(self, message, level='info'):
        """Publish status telemetry."""


class CompositePublisher:
    """Fan out identical telemetry to multiple transports."""

    def __init__(self, publishers):
        """Store the ordered publisher sequence."""
        self.publishers = tuple(publishers)

    @property
    def messages(self):
        """Return messages recorded by all child publishers."""
        combined = []
        for publisher in self.publishers:
            combined.extend(publisher.messages)
        return combined

    def connect(self):
        """Connect every child publisher."""
        for publisher in self.publishers:
            publisher.connect()

    def close(self):
        """Close every child publisher."""
        for publisher in self.publishers:
            publisher.close()

    def publish(self, suffix, payload):
        """Publish one payload through every child."""
        for publisher in self.publishers:
            publisher.publish(suffix, payload)

    def publish_state(self, payload):
        """Publish vessel state through every child."""
        for publisher in self.publishers:
            publisher.publish_state(payload)

    def publish_control(self, payload):
        """Publish control state through every child."""
        for publisher in self.publishers:
            publisher.publish_control(payload)

    def publish_status(self, message, level='info'):
        """Publish status through every child."""
        for publisher in self.publishers:
            publisher.publish_status(message, level=level)
