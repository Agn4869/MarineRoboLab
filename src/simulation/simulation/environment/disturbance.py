# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Explicit acceleration disturbances for black-box 3DOF models."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class AccelerationDisturbance3DOF:
    """Store additive FRD acceleration with unambiguous SI units."""

    surge_m_s2: float = 0.0
    sway_m_s2: float = 0.0
    yaw_rad_s2: float = 0.0

    def __post_init__(self):
        """Reject non-finite disturbance values."""
        values = (
            self.surge_m_s2,
            self.sway_m_s2,
            self.yaw_rad_s2,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('disturbance values must be finite')

    def vector_frd(self):
        """Return [u_dot, v_dot, r_dot] disturbance in FRD order."""
        return np.array(
            [
                self.surge_m_s2,
                self.sway_m_s2,
                self.yaw_rad_s2,
            ],
            dtype=float,
        )
