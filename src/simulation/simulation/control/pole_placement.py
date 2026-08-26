# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Pole-placement PID adapted from PythonVehicleSimulator."""

from dataclasses import dataclass
import math

from simulation.control.reference_model import ThirdOrderReferenceModel
from simulation.core.angles import shortest_angle_difference_rad


@dataclass(frozen=True)
class PolePlacementConfig:
    """Store scalar plant terms and desired closed-loop pole settings."""

    mass: float
    damping: float
    stiffness: float = 0.0
    natural_frequency: float = 1.0
    damping_ratio: float = 1.0
    output_limits: tuple = (None, None)


def pole_placement_gains(config):
    """Return PID gains derived from the configured scalar plant model."""
    if not isinstance(config, PolePlacementConfig):
        raise TypeError('config must be a PolePlacementConfig')

    values = (
        config.mass,
        config.damping,
        config.stiffness,
        config.natural_frequency,
        config.damping_ratio,
    )
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError('pole-placement values must be finite')
    if config.mass <= 0.0:
        raise ValueError('mass must be positive')
    if config.natural_frequency <= 0.0:
        raise ValueError('natural_frequency must be positive')
    if config.damping_ratio <= 0.0:
        raise ValueError('damping_ratio must be positive')

    kp = (
        config.mass * config.natural_frequency**2
        - config.stiffness
    )
    kd = (
        2.0
        * config.mass
        * config.damping_ratio
        * config.natural_frequency
        - config.damping
    )
    ki = config.natural_frequency * kp / 10.0
    return kp, ki, kd


class PolePlacementPID:
    """Track a smooth scalar reference using pole-placement PID gains."""

    def __init__(self, config, reference_model, wrap_angle=False):
        """Store controller settings and reset the integral state."""
        if not isinstance(reference_model, ThirdOrderReferenceModel):
            raise TypeError(
                'reference_model must be a ThirdOrderReferenceModel'
            )
        self.config = config
        self.reference_model = reference_model
        self.wrap_angle = bool(wrap_angle)
        self.kp, self.ki, self.kd = pole_placement_gains(config)
        self.output_min, self.output_max = _limits(
            config.output_limits
        )
        self.reset()

    def reset(self):
        """Clear the accumulated tracking error."""
        self.integral_error = 0.0

    def update(self, measured_value, measured_rate, reference, dt):
        """Return one control output and advance controller state."""
        measured_value = float(measured_value)
        measured_rate = float(measured_rate)
        reference = float(reference)
        dt = float(dt)
        values = (measured_value, measured_rate, reference, dt)
        if not all(math.isfinite(value) for value in values):
            raise ValueError('controller inputs must be finite')
        if dt <= 0.0:
            raise ValueError('dt must be positive')

        target = reference
        if self.wrap_angle:
            target = (
                self.reference_model.value
                + shortest_angle_difference_rad(
                    reference,
                    self.reference_model.value,
                )
            )

        desired_value, desired_rate, _ = self.reference_model.update(
            target,
            dt,
        )
        value_error = measured_value - desired_value
        if self.wrap_angle:
            value_error = shortest_angle_difference_rad(
                measured_value,
                desired_value,
            )
        rate_error = measured_rate - desired_rate

        candidate_integral = self.integral_error + dt * value_error
        raw_output = (
            -self.kp * value_error
            - self.kd * rate_error
            - self.ki * candidate_integral
        )
        output = _clamp(
            raw_output,
            self.output_min,
            self.output_max,
        )

        if output == raw_output:
            self.integral_error = candidate_integral
        return output


def _limits(values):
    if len(values) != 2:
        raise ValueError('output_limits must contain two values')
    lower = -math.inf if values[0] is None else float(values[0])
    upper = math.inf if values[1] is None else float(values[1])
    if lower >= upper:
        raise ValueError('output limit lower value must be below upper')
    return lower, upper


def _clamp(value, lower, upper):
    return min(max(float(value), lower), upper)
