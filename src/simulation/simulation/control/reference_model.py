# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Smooth scalar references for marine motion controllers."""

import math


class ThirdOrderReferenceModel:
    """Generate smooth desired position, rate, and acceleration."""

    def __init__(
        self,
        natural_frequency,
        damping_ratio,
        maximum_rate,
        initial_value=0.0,
    ):
        """Configure the reference dynamics and initial desired value."""
        values = (
            natural_frequency,
            damping_ratio,
            maximum_rate,
            initial_value,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('reference-model values must be finite')
        if natural_frequency <= 0.0:
            raise ValueError('natural_frequency must be positive')
        if damping_ratio <= 0.0:
            raise ValueError('damping_ratio must be positive')
        if maximum_rate <= 0.0:
            raise ValueError('maximum_rate must be positive')

        self.natural_frequency = float(natural_frequency)
        self.damping_ratio = float(damping_ratio)
        self.maximum_rate = float(maximum_rate)
        self.reset(initial_value)

    def reset(self, value=0.0):
        """Reset the desired value and clear rate and acceleration."""
        value = float(value)
        if not math.isfinite(value):
            raise ValueError('value must be finite')
        self.value = value
        self.rate = 0.0
        self.acceleration = 0.0

    def update(self, reference, dt):
        """Advance the reference model by one positive time step."""
        reference = float(reference)
        dt = float(dt)
        if not math.isfinite(reference):
            raise ValueError('reference must be finite')
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError('dt must be finite and positive')

        frequency = self.natural_frequency
        damping = self.damping_ratio
        jerk = (
            frequency**3 * (reference - self.value)
            - (2.0 * damping + 1.0) * frequency**2 * self.rate
            - (2.0 * damping + 1.0)
            * frequency
            * self.acceleration
        )

        self.value += dt * self.rate
        self.rate += dt * self.acceleration
        self.acceleration += dt * jerk
        self.rate = min(
            max(self.rate, -self.maximum_rate),
            self.maximum_rate,
        )

        return self.value, self.rate, self.acceleration
