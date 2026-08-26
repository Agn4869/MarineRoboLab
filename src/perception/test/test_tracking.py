# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for the minimal obstacle tracker."""

from marine_perception.fusion import FusedDetection
from marine_perception.observation import ObservationMedium
from marine_perception.observation import SensorSource
from marine_perception.tracking import NearestNeighborTracker


def measurement(x_value):
    """Build one fused camera-LiDAR measurement."""
    return FusedDetection(
        class_name='boat',
        confidence=0.9,
        position_m=(x_value, 0.0, 0.5),
        size_m=(2.0, 1.0, 1.0),
        source_mask=SensorSource.CAMERA | SensorSource.LIDAR,
        medium=ObservationMedium.SURFACE,
    )


def test_tracker_preserves_id_and_estimates_velocity():
    tracker = NearestNeighborTracker(position_alpha=1.0, velocity_alpha=1.0)

    first = tracker.update([measurement(10.0)], 1.0)
    second = tracker.update([measurement(11.0)], 2.0)

    assert first[0].track_id == second[0].track_id
    assert second[0].velocity_m_s == (1.0, 0.0, 0.0)
    assert second[0].range_m == 11.0


def test_expired_detection_receives_a_new_id():
    tracker = NearestNeighborTracker(hold_time=0.5)
    first = tracker.update([measurement(10.0)], 1.0)
    second = tracker.update([measurement(10.0)], 2.0)

    assert first[0].track_id != second[0].track_id
