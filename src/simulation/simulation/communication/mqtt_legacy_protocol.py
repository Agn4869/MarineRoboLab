# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Validate the legacy 0411 telemetry and 0361 control JSON payloads."""

from dataclasses import asdict, dataclass
import json
import math


@dataclass(frozen=True)
class Telemetry0411:
    """One vessel state received from MQTT topic 0411."""

    longitude: float
    latitude: float
    height: float
    speed: float
    course: float
    heading: float
    headingAcc: float
    eastSpeed: float
    northSpeed: float
    verticalSpeed: float
    pitch: float
    rolling: float
    angularX: float
    angularY: float
    angularZ: float
    accX: float
    accY: float
    accZ: float
    deviceState: float

    def __post_init__(self):
        values = asdict(self)
        if not all(math.isfinite(value) for value in values.values()):
            raise ValueError('0411 values must be finite numbers')
        if not -180.0 <= self.longitude <= 180.0:
            raise ValueError('longitude must be within [-180, 180]')
        if not -90.0 <= self.latitude <= 90.0:
            raise ValueError('latitude must be within [-90, 90]')
        if self.speed < 0.0:
            raise ValueError('speed must be non-negative')
        object.__setattr__(self, 'course', self.course % 360.0)
        object.__setattr__(self, 'heading', self.heading % 360.0)

    def to_json(self):
        """Return compact JSON with the exact legacy field names."""
        return json.dumps(
            asdict(self),
            ensure_ascii=False,
            separators=(',', ':'),
        )


@dataclass(frozen=True)
class Control0361:
    """One actuator command published to MQTT topic 0361."""

    accL: float
    accR: float
    rudderL: float
    rudderR: float
    tipBuckL: float
    tipBuckR: float

    def __post_init__(self):
        if not all(math.isfinite(value) for value in asdict(self).values()):
            raise ValueError('0361 values must be finite numbers')
        if not 0.0 <= self.accL <= 100.0:
            raise ValueError('accL must be within [0, 100] percent')
        if not 0.0 <= self.accR <= 100.0:
            raise ValueError('accR must be within [0, 100] percent')
        for name in ('rudderL', 'rudderR', 'tipBuckL', 'tipBuckR'):
            if not -100.0 <= getattr(self, name) <= 100.0:
                raise ValueError(
                    f'{name} must be within [-100, 100] percent'
                )

    def to_json(self):
        """Return compact JSON with the exact legacy field names."""
        return json.dumps(
            asdict(self),
            ensure_ascii=False,
            separators=(',', ':'),
        )


def parse_0411(payload):
    """Parse a strict UTF-8 JSON 0411 telemetry payload."""
    document = _json_object(payload, '0411')
    return _build_dataclass(Telemetry0411, document, '0411')


def parse_0361(payload):
    """Parse a strict UTF-8 JSON 0361 control payload."""
    document = _json_object(payload, '0361')
    return _build_dataclass(Control0361, document, '0361')


def _json_object(payload, protocol_name):
    if isinstance(payload, bytes):
        try:
            payload = payload.decode('utf-8')
        except UnicodeDecodeError as error:
            raise ValueError(
                f'{protocol_name} payload must be UTF-8'
            ) from error
    try:
        document = json.loads(payload)
    except (TypeError, json.JSONDecodeError) as error:
        raise ValueError(
            f'{protocol_name} payload must be valid JSON'
        ) from error
    if not isinstance(document, dict):
        raise ValueError(f'{protocol_name} payload must be a JSON object')
    return document


def _build_dataclass(data_type, document, protocol_name):
    expected = tuple(data_type.__dataclass_fields__)
    missing = [key for key in expected if key not in document]
    if missing:
        raise ValueError(
            f'{protocol_name} missing field(s): {", ".join(missing)}'
        )
    try:
        values = {key: float(document[key]) for key in expected}
    except (TypeError, ValueError) as error:
        raise ValueError(
            f'{protocol_name} fields must be numbers'
        ) from error
    return data_type(**values)
