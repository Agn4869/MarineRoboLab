# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Command levels shared above model-specific actuator interfaces."""

from dataclasses import dataclass
from enum import Enum
import math


class CommandLevel(str, Enum):
    """Identify which layer currently controls a vessel."""

    WAYPOINT_MISSION = 'waypoint_mission'
    SPEED_HEADING = 'speed_heading'
    DEPTH_REFERENCE = 'depth_reference'
    DIRECT_ACTUATOR = 'direct_actuator'


@dataclass(frozen=True)
class SpeedHeadingReference:
    """Store a model-independent desired speed and NED heading."""

    desired_speed_m_s: float
    desired_heading_rad: float

    def __post_init__(self):
        """Validate reference units and limits."""
        values = (self.desired_speed_m_s, self.desired_heading_rad)
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('speed-heading reference must be finite')
        if self.desired_speed_m_s < 0.0:
            raise ValueError('desired_speed_m_s must be non-negative')


@dataclass(frozen=True)
class DepthReference:
    """Store a desired positive-down depth and optional depth rate."""

    desired_depth_m: float
    desired_depth_rate_m_s: float = 0.0

    def __post_init__(self):
        """Validate positive-down depth-reference values."""
        values = (
            self.desired_depth_m,
            self.desired_depth_rate_m_s,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('depth reference must be finite')
        if self.desired_depth_m < 0.0:
            raise ValueError('desired_depth_m must be non-negative')
