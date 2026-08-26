# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for mission geometry checks used by formation planning."""

from marine_formation import Geofence
from marine_formation import PlatformCapability
from marine_formation import PointNE
from marine_formation import audit_path
from marine_formation import find_self_intersections
from marine_formation import smooth_path_chaikin


def test_chaikin_smoothing_preserves_endpoints_and_adds_points():
    path = [PointNE(0.0, 0.0), PointNE(10.0, 0.0), PointNE(10.0, 10.0)]

    smoothed = smooth_path_chaikin(path, refinements=1)

    assert smoothed[0] == path[0]
    assert smoothed[-1] == path[-1]
    assert len(smoothed) > len(path)


def test_self_intersection_detects_crossing_segments():
    path = [
        PointNE(0.0, 0.0),
        PointNE(10.0, 10.0),
        PointNE(0.0, 10.0),
        PointNE(10.0, 0.0),
    ]

    intersections = find_self_intersections(path)

    assert len(intersections) == 1
    assert intersections[0].first_segment == 0
    assert intersections[0].second_segment == 2


def test_geofence_rejects_waypoint_in_exclusion():
    geofence = Geofence(
        boundary=(
            PointNE(0.0, 0.0),
            PointNE(20.0, 0.0),
            PointNE(20.0, 20.0),
            PointNE(0.0, 20.0),
        ),
        exclusions=((
            PointNE(8.0, 8.0),
            PointNE(12.0, 8.0),
            PointNE(12.0, 12.0),
            PointNE(8.0, 12.0),
        ),),
    )

    issues = audit_path([
        PointNE(1.0, 1.0),
        PointNE(10.0, 10.0),
    ], geofence=geofence)

    assert any(issue.code == 'geofence_point' for issue in issues)


def test_platform_turn_radius_flags_tight_corner():
    issues = audit_path(
        [PointNE(0.0, 0.0), PointNE(1.0, 0.0), PointNE(1.0, 1.0)],
        platform=PlatformCapability(minimum_turn_radius_m=5.0),
    )

    assert any(issue.code == 'turn_radius' for issue in issues)


def test_coverage_gap_flags_wide_lawnmower_spacing():
    path = [
        PointNE(0.0, 0.0),
        PointNE(100.0, 0.0),
        PointNE(100.0, 12.0),
        PointNE(0.0, 12.0),
    ]

    issues = audit_path(
        path,
        platform=PlatformCapability(
            minimum_turn_radius_m=0.0,
            swath_width_m=10.0,
            required_overlap_ratio=0.0,
        ),
    )

    assert any(issue.code == 'coverage_gap' for issue in issues)