# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Constant horizontal water current in internal NED and FRD frames."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class ConstantCurrentNED:
    """Describe a constant current using marine heading convention."""

    speed_m_s: float = 0.0
    direction_heading_rad: float = 0.0

    def __post_init__(self):
        """Validate current speed and direction."""
        values = (self.speed_m_s, self.direction_heading_rad)
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('current values must be finite')
        if self.speed_m_s < 0.0:
            raise ValueError('speed_m_s must be non-negative')

    def velocity_ned(self):
        """Return current velocity [north, east, down] in m/s."""
        north = self.speed_m_s * math.cos(
            self.direction_heading_rad
        )
        east = self.speed_m_s * math.sin(
            self.direction_heading_rad
        )
        return np.array([north, east, 0.0])

    def velocity_frd(self, vessel_heading_rad):
        """Return current velocity in vessel FRD coordinates."""
        if not math.isfinite(float(vessel_heading_rad)):
            raise ValueError('vessel_heading_rad must be finite')

        north, east, _ = self.velocity_ned()
        cosine = math.cos(vessel_heading_rad)
        sine = math.sin(vessel_heading_rad)
        surge = cosine * north + sine * east
        sway = -sine * north + cosine * east
        return np.array([surge, sway, 0.0])
