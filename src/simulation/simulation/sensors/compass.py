# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Reproducible compass bias, sampled noise and first-order filtering."""

from dataclasses import dataclass
import math
import random


@dataclass(frozen=True)
class CompassNoiseConfig:
    """Configure the reference Simulink compass disturbance model."""

    variance_deg2: float = 0.2
    sample_period_s: float = 10.0
    damping_per_s: float = 0.6
    noise_seed: int | None = 1
    bias_seed: int | None = 2
    bias_deg: float | None = None

    def __post_init__(self):
        """Validate compass noise and filter parameters."""
        values = (
            self.variance_deg2,
            self.sample_period_s,
            self.damping_per_s,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('compass parameters must be finite')
        if self.variance_deg2 < 0.0:
            raise ValueError('variance_deg2 must be non-negative')
        if self.sample_period_s <= 0.0:
            raise ValueError('sample_period_s must be positive')
        if self.damping_per_s < 0.0:
            raise ValueError('damping_per_s must be non-negative')
        if self.bias_deg is not None:
            if not math.isfinite(float(self.bias_deg)):
                raise ValueError('bias_deg must be finite')


class CompassSensor:
    """Measure heading with deterministic sampled noise and bias."""

    def __init__(self, config=None):
        """Create a compass from an optional noise configuration."""
        self.config = config or CompassNoiseConfig()
        if not isinstance(self.config, CompassNoiseConfig):
            raise TypeError('config must be a CompassNoiseConfig')
        self.reset()

    @property
    def noise_deg(self):
        """Return the current filtered noise in degrees."""
        return self._noise_deg

    @property
    def bias_deg(self):
        """Return the fixed compass bias in degrees."""
        return self._bias_deg

    def reset(self):
        """Reset random generators, sampled noise and bias."""
        self._noise_rng = random.Random(self.config.noise_seed)
        self._bias_rng = random.Random(self.config.bias_seed)
        self._noise_deg = 0.0
        self._current_sample_deg = 0.0
        self._next_sample_time_s = 0.0
        self._bias_deg = (
            float(self.config.bias_deg)
            if self.config.bias_deg is not None
            else float(round(self._bias_rng.random() * 20.0 - 10.0))
        )

    def measure_heading_rad(
        self,
        true_heading_rad,
        simulation_time_s,
        dt,
    ):
        """Return measured heading in [0, 2*pi) radians."""
        values = (true_heading_rad, simulation_time_s, dt)
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('compass inputs must be finite')
        if simulation_time_s < 0.0:
            raise ValueError('simulation_time_s must be non-negative')
        if dt <= 0.0:
            raise ValueError('dt must be positive')

        if simulation_time_s + 1e-12 >= self._next_sample_time_s:
            standard_deviation = math.sqrt(self.config.variance_deg2)
            self._current_sample_deg = self._noise_rng.gauss(
                0.0,
                standard_deviation,
            )
            self._next_sample_time_s += self.config.sample_period_s

        noise_rate = (
            self._current_sample_deg
            - self.config.damping_per_s * self._noise_deg
        )
        self._noise_deg += float(dt) * noise_rate

        measured_deg = (
            math.degrees(true_heading_rad)
            + self._noise_deg
            + self._bias_deg
        ) % 360.0
        return math.radians(measured_deg)
