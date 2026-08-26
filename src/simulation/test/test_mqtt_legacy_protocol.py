# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for the legacy MQTT 0411/0361 protocol boundary."""

import json

import pytest

from simulation.communication.mqtt_legacy_protocol import Control0361
from simulation.communication.mqtt_legacy_protocol import parse_0361
from simulation.communication.mqtt_legacy_protocol import parse_0411
from simulation.communication.mqtt_legacy_protocol import Telemetry0411


def telemetry_payload(**updates):
    document = {
        'longitude': 113.5895,
        'latitude': 22.3602,
        'height': 1.0,
        'speed': 1.2,
        'course': 90.0,
        'heading': 450.0,
        'headingAcc': 0.0,
        'eastSpeed': 1.2,
        'northSpeed': 0.0,
        'verticalSpeed': 0.0,
        'pitch': 0.0,
        'rolling': 0.0,
        'angularX': 0.0,
        'angularY': 0.0,
        'angularZ': 0.0,
        'accX': 0.0,
        'accY': 0.0,
        'accZ': 9.81,
        'deviceState': 1,
    }
    document.update(updates)
    return json.dumps(document)


def test_parse_0411_preserves_protocol_and_normalizes_angles():
    telemetry = parse_0411(telemetry_payload().encode('utf-8'))

    assert telemetry.longitude == pytest.approx(113.5895)
    assert telemetry.latitude == pytest.approx(22.3602)
    assert telemetry.heading == pytest.approx(90.0)
    assert telemetry.speed == pytest.approx(1.2)
    assert telemetry.deviceState == pytest.approx(1.0)


def test_telemetry_0411_round_trip_uses_exact_field_names():
    telemetry = Telemetry0411(**json.loads(telemetry_payload()))
    parsed = parse_0411(telemetry.to_json())

    assert parsed == telemetry
    assert list(json.loads(telemetry.to_json())) == list(
        Telemetry0411.__dataclass_fields__
    )


def test_control_0361_round_trip_uses_exact_field_names():
    command = Control0361(1.0, 2.0, 3.0, 4.0, 5.0, 6.0)
    parsed = parse_0361(command.to_json())

    assert parsed == command
    assert set(json.loads(command.to_json())) == {
        'accL', 'accR', 'rudderL', 'rudderR', 'tipBuckL', 'tipBuckR'
    }


@pytest.mark.parametrize('updates', [
    {'accL': -1.0},
    {'accR': 101.0},
    {'rudderL': -101.0},
    {'rudderR': 101.0},
    {'tipBuckL': -101.0},
    {'tipBuckR': 101.0},
])
def test_control_0361_rejects_values_outside_percent_ranges(updates):
    document = {
        'accL': 20.0,
        'accR': 20.0,
        'rudderL': 0.0,
        'rudderR': 0.0,
        'tipBuckL': 0.0,
        'tipBuckR': 0.0,
    }
    document.update(updates)

    with pytest.raises(ValueError):
        parse_0361(json.dumps(document))


@pytest.mark.parametrize(
    'payload',
    [
        '{}',
        '[]',
        telemetry_payload(latitude=91.0),
        telemetry_payload(speed=-1.0),
        telemetry_payload(accX='not-a-number'),
    ],
)
def test_parse_0411_rejects_invalid_payload(payload):
    with pytest.raises(ValueError):
        parse_0411(payload)
