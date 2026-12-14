# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for the ROS-independent operator UI core."""

import math

from marine_operator_ui import enu_to_wgs84
from marine_operator_ui import quaternion_to_heading_deg
from marine_operator_ui import VesselStore
from marine_operator_ui import VesselTelemetry
from marine_operator_ui import wgs84_to_enu
from marine_operator_ui.http_server import resolve_tile_path as _resolve_tile_path
from marine_operator_ui.topics import _topic_pattern
from marine_operator_ui.topics import _vessel_id_from_topic
from marine_operator_ui.http_server import resolve_static_path
import pytest


def telemetry(vessel_id, longitude_deg, received_time_s=10.0):
    """Build one valid telemetry sample."""
    return VesselTelemetry(
        vessel_id=vessel_id,
        latitude_deg=30.0,
        longitude_deg=longitude_deg,
        heading_deg=370.0,
        speed_m_s=1.5,
        received_time_s=received_time_s,
    )


def test_local_enu_wgs84_round_trip():
    latitude_deg, longitude_deg = enu_to_wgs84(
        125.0,
        -48.0,
        30.0,
        114.0,
    )

    east_m, north_m = wgs84_to_enu(
        latitude_deg,
        longitude_deg,
        30.0,
        114.0,
    )

    assert east_m == pytest.approx(125.0)
    assert north_m == pytest.approx(-48.0)


def test_ros_enu_yaw_converts_to_compass_heading():
    yaw_rad = math.pi * 0.5

    heading_deg = quaternion_to_heading_deg(
        0.0,
        0.0,
        math.sin(yaw_rad * 0.5),
        math.cos(yaw_rad * 0.5),
    )

    assert heading_deg == pytest.approx(0.0)


def test_store_supports_arbitrary_vessel_ids_and_bounded_tracks():
    store = VesselStore(max_track_points=2)
    store.update(telemetry('alpha', 114.0))
    store.update(telemetry('alpha', 114.1))
    store.update(telemetry('alpha', 114.2))
    store.update(telemetry('leader', 115.0))

    snapshot = store.snapshot(now_s=12.0)

    assert [entry['vessel_id'] for entry in snapshot] == ['alpha', 'leader']
    assert snapshot[0]['heading_deg'] == pytest.approx(10.0)
    assert snapshot[0]['age_s'] == pytest.approx(2.0)
    assert snapshot[0]['track'] == [[114.1, 30.0], [114.2, 30.0]]


def test_store_starts_a_new_track_after_telemetry_gap():
    store = VesselStore(max_track_points=10, track_reset_gap_s=10.0)
    store.update(telemetry('alpha', 114.0, received_time_s=10.0))
    store.update(telemetry('alpha', 114.1, received_time_s=11.0))

    store.update(telemetry('alpha', 115.0, received_time_s=22.0))

    snapshot = store.snapshot(now_s=22.0)
    assert snapshot[0]['track'] == [[115.0, 30.0]]


def test_invalid_telemetry_is_rejected():
    with pytest.raises(ValueError, match='latitude_deg'):
        VesselTelemetry('vessel_1', 91.0, 114.0, 0.0, 0.0, 0.0)


def test_local_tile_path_is_resolved_inside_configured_root(tmp_path):
    tile = tmp_path / '17' / '24699' / '4958.png'
    tile.parent.mkdir(parents=True)
    tile.write_bytes(b'png')

    resolved = _resolve_tile_path(
        tmp_path,
        10,
        19,
        '/tiles/17/24699/4958.png',
    )

    assert resolved == tile


@pytest.mark.parametrize('request_path', [
    '/tiles/9/24699/4958.png',
    '/tiles/17/24699/missing.png',
    '/tiles/17/24699/../../secret.png',
    '/tiles/17/24699/4958.jpg',
])
def test_invalid_or_missing_local_tile_is_rejected(tmp_path, request_path):
    assert _resolve_tile_path(tmp_path, 10, 19, request_path) is None


def test_static_asset_is_resolved_inside_web_root(tmp_path):
    asset = tmp_path / 'css' / 'operator.css'
    asset.parent.mkdir(parents=True)
    asset.write_text('body {}', encoding='utf-8')

    assert resolve_static_path(tmp_path.resolve(), '/css/operator.css') == asset


@pytest.mark.parametrize('request_path', [
    '/../package.xml',
    '/css/../../package.xml',
    '/missing.js',
])
def test_static_asset_cannot_escape_web_root(tmp_path, request_path):
    assert resolve_static_path(tmp_path.resolve(), request_path) is None


def test_vessel_id_is_discovered_from_standard_topic_name():
    assert _vessel_id_from_topic(
        '/vessels/{vessel_id}/odometry',
        '/vessels/leader/odometry',
    ) == 'leader'
    assert _vessel_id_from_topic(
        '/vessels/{vessel_id}/odometry',
        '/other/leader/odometry',
    ) is None


def test_custom_topic_template_supports_dynamic_discovery():
    assert _vessel_id_from_topic(
        '/fleet/{vessel_id}/fix',
        '/fleet/boat_07/fix',
    ) == 'boat_07'


@pytest.mark.parametrize('template', [
    '/vessels/odometry',
    '/vessels/{vessel_id}/{vessel_id}/odometry',
])
def test_discovery_template_requires_one_vessel_placeholder(template):
    with pytest.raises(ValueError, match='exactly one'):
        _topic_pattern(template)
