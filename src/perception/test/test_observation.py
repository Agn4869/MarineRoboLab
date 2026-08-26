# Copyright 2026 WangHR
# Licensed under the MIT License.

from marine_perception import ObservationMedium
from marine_perception import ObstacleObservation
from marine_perception import SensorSource
import pytest


def make_observation(**overrides):
    values = {
        'track_id': 7,
        'class_name': 'vessel',
        'classification_confidence': 0.9,
        'existence_probability': 0.95,
        'position_m': (12.0, -3.0, 0.0),
        'velocity_m_s': (1.2, 0.1, 0.0),
        'size_m': (4.0, 1.5, 1.0),
        'range_m': 12.4,
        'bearing_rad': -0.25,
        'source_mask': SensorSource.CAMERA | SensorSource.RADAR,
        'medium': ObservationMedium.SURFACE,
    }
    values.update(overrides)
    return ObstacleObservation(**values)


def test_camera_radar_observation_preserves_source_mask():
    observation = make_observation()

    assert observation.track_id == 7
    assert observation.source_mask & SensorSource.CAMERA
    assert observation.source_mask & SensorSource.RADAR
    assert observation.medium is ObservationMedium.SURFACE


def test_camera_lidar_is_distinct_from_marine_radar():
    observation = make_observation(
        source_mask=SensorSource.CAMERA | SensorSource.LIDAR,
    )

    assert observation.source_mask & SensorSource.LIDAR
    assert not observation.source_mask & SensorSource.RADAR


@pytest.mark.parametrize(
    'field,value',
    [
        ('classification_confidence', 1.1),
        ('existence_probability', -0.1),
        ('range_m', -1.0),
        ('source_mask', SensorSource.NONE),
        ('size_m', (1.0, -1.0, 1.0)),
    ],
)
def test_invalid_observation_is_rejected(field, value):
    with pytest.raises(ValueError):
        make_observation(**{field: value})
