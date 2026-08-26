# Copyright 2026 WangHR
# Licensed under the MIT License.

"""ROS-independent obstacle observation contract for perception algorithms."""

from dataclasses import dataclass
from enum import IntEnum
from enum import IntFlag
import math


class SensorSource(IntFlag):
    """Identify the sensor sources supporting one observation."""

    NONE = 0
    CAMERA = 1
    RADAR = 2
    SONAR = 4
    LIDAR = 8


class ObservationMedium(IntEnum):
    """Identify whether an obstacle is on the surface or underwater."""

    UNKNOWN = 0
    SURFACE = 1
    UNDERWATER = 2


def _finite_vector(values, name):
    vector = tuple(float(value) for value in values)
    if len(vector) != 3:
        raise ValueError(f'{name} must contain exactly three values')
    if not all(math.isfinite(value) for value in vector):
        raise ValueError(f'{name} must contain only finite values')
    return vector


def _probability(value, name):
    value = float(value)
    if not math.isfinite(value) or not 0.0 <= value <= 1.0:
        raise ValueError(f'{name} must be within [0, 1]')
    return value


@dataclass(frozen=True)
class ObstacleObservation:
    """Store one frame-relative observation before ROS serialization."""

    track_id: int
    class_name: str
    classification_confidence: float
    existence_probability: float
    position_m: tuple[float, float, float]
    velocity_m_s: tuple[float, float, float]
    size_m: tuple[float, float, float]
    range_m: float
    bearing_rad: float
    source_mask: SensorSource
    medium: ObservationMedium = ObservationMedium.UNKNOWN

    def __post_init__(self):
        """Normalize enum/vector fields and reject invalid observations."""
        if isinstance(self.track_id, bool) or int(self.track_id) < 0:
            raise ValueError('track_id must be a non-negative integer')
        object.__setattr__(self, 'track_id', int(self.track_id))

        class_name = str(self.class_name).strip()
        if not class_name:
            raise ValueError('class_name must not be empty')
        object.__setattr__(self, 'class_name', class_name)

        object.__setattr__(
            self,
            'classification_confidence',
            _probability(
                self.classification_confidence,
                'classification_confidence',
            ),
        )
        object.__setattr__(
            self,
            'existence_probability',
            _probability(
                self.existence_probability,
                'existence_probability',
            ),
        )
        object.__setattr__(
            self,
            'position_m',
            _finite_vector(self.position_m, 'position_m'),
        )
        object.__setattr__(
            self,
            'velocity_m_s',
            _finite_vector(self.velocity_m_s, 'velocity_m_s'),
        )
        size = _finite_vector(self.size_m, 'size_m')
        if any(value < 0.0 for value in size):
            raise ValueError('size_m values must be non-negative')
        object.__setattr__(self, 'size_m', size)

        range_m = float(self.range_m)
        if not math.isfinite(range_m) or range_m < 0.0:
            raise ValueError('range_m must be finite and non-negative')
        object.__setattr__(self, 'range_m', range_m)

        bearing_rad = float(self.bearing_rad)
        if not math.isfinite(bearing_rad):
            raise ValueError('bearing_rad must be finite')
        object.__setattr__(self, 'bearing_rad', bearing_rad)

        source_mask = SensorSource(self.source_mask)
        allowed_sources = (
            SensorSource.CAMERA
            | SensorSource.RADAR
            | SensorSource.SONAR
            | SensorSource.LIDAR
        )
        if source_mask == SensorSource.NONE:
            raise ValueError('source_mask must contain at least one sensor')
        if int(source_mask) & ~int(allowed_sources):
            raise ValueError('source_mask contains an unsupported sensor bit')
        object.__setattr__(self, 'source_mask', source_mask)
        object.__setattr__(self, 'medium', ObservationMedium(self.medium))
