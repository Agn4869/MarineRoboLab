# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Minimal simulated sensors for ArmsAUV longitudinal control."""

from dataclasses import dataclass
import math

import numpy as np

from simulation.core.angles import wrap_to_pi
from simulation.dynamics.armsauv_longitudinal import (
    ArmsAUVLongitudinalState,
)


@dataclass(frozen=True)
class ArmsAUVSensorSample:
    """Depth and pitch observations required by depth controllers."""

    depth_m: float
    pitch_rad: float
    pitch_rate_rad_s: float

    def __post_init__(self):
        """Reject non-finite sensor values."""
        values = (self.depth_m, self.pitch_rad, self.pitch_rate_rad_s)
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('ArmsAUV sensor values must be finite')


class ArmsAUVSensorModel:
    """Generate reproducible depth and longitudinal IMU observations."""

    def __init__(
        self,
        depth_bias_m=0.0,
        depth_std_m=0.0,
        pitch_bias_rad=0.0,
        pitch_std_rad=0.0,
        pitch_rate_bias_rad_s=0.0,
        pitch_rate_std_rad_s=0.0,
        seed=None,
    ):
        """Configure constant biases, white-noise levels, and RNG seed."""
        self.depth_bias_m = self._finite(depth_bias_m, 'depth_bias_m')
        self.depth_std_m = self._standard_deviation(
            depth_std_m, 'depth_std_m'
        )
        self.pitch_bias_rad = self._finite(
            pitch_bias_rad, 'pitch_bias_rad'
        )
        self.pitch_std_rad = self._standard_deviation(
            pitch_std_rad, 'pitch_std_rad'
        )
        self.pitch_rate_bias_rad_s = self._finite(
            pitch_rate_bias_rad_s, 'pitch_rate_bias_rad_s'
        )
        self.pitch_rate_std_rad_s = self._standard_deviation(
            pitch_rate_std_rad_s, 'pitch_rate_std_rad_s'
        )
        self._rng = np.random.default_rng(seed)

    @staticmethod
    def _finite(value, name):
        value = float(value)
        if not math.isfinite(value):
            raise ValueError(f'{name} must be finite')
        return value

    @classmethod
    def _standard_deviation(cls, value, name):
        value = cls._finite(value, name)
        if value < 0.0:
            raise ValueError(f'{name} must be non-negative')
        return value

    def sample(self, state):
        """Return one noisy observation from a longitudinal truth state."""
        if not isinstance(state, ArmsAUVLongitudinalState):
            raise TypeError('state must be an ArmsAUVLongitudinalState')

        depth = (
            state.depth_m
            + self.depth_bias_m
            + self._rng.normal(0.0, self.depth_std_m)
        )
        pitch = wrap_to_pi(
            state.pitch_rad
            + self.pitch_bias_rad
            + self._rng.normal(0.0, self.pitch_std_rad)
        )
        pitch_rate = (
            state.pitch_rate_rad_s
            + self.pitch_rate_bias_rad_s
            + self._rng.normal(0.0, self.pitch_rate_std_rad_s)
        )
        return ArmsAUVSensorSample(
            depth_m=depth,
            pitch_rad=pitch,
            pitch_rate_rad_s=pitch_rate,
        )
