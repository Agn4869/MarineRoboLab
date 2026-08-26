# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for marine obstacle ROS serialization."""

from builtin_interfaces.msg import Time

from marine_perception import ObservationMedium
from marine_perception import ObstacleObservation
from marine_perception import SensorSource
from marine_perception.ros_messages import to_tracked_obstacle_array


def test_observation_serializes_to_common_interface():
    observation = ObstacleObservation(
        track_id=3,
        class_name='buoy',
        classification_confidence=0.8,
        existence_probability=0.8,
        position_m=(5.0, 1.0, 0.4),
        velocity_m_s=(0.2, 0.0, 0.0),
        size_m=(0.4, 0.4, 0.8),
        range_m=5.1,
        bearing_rad=0.2,
        source_mask=SensorSource.CAMERA | SensorSource.LIDAR,
        medium=ObservationMedium.SURFACE,
    )
    message = to_tracked_obstacle_array(
        [observation],
        stamp=Time(sec=7),
        frame_id='base_link',
    )

    assert message.header.frame_id == 'base_link'
    assert message.obstacles[0].track_id == 3
    assert message.obstacles[0].source_mask == 9
