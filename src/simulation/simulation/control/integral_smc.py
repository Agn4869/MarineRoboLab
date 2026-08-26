# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Integral sliding-mode heading control for Nomoto-style vessels."""

from dataclasses import dataclass
import math

from simulation.control.reference_model import ThirdOrderReferenceModel
from simulation.core.angles import shortest_angle_difference_rad


@dataclass(frozen=True)
class IntegralSMCConfig:
    """Store Nomoto and sliding-surface parameters with rudder limits."""

    nomoto_time_constant: float
    nomoto_gain: float
    derivative_gain: float
    switching_gain: float
    lambda_gain: float
    boundary_layer: float
    rudder_limit_rad: float


class IntegralSlidingModeHeadingController:
    """Calculate bounded rudder commands using integral sliding mode."""

    def __init__(self, config, reference_model):
        """Validate configuration and initialize the integral state."""
        if not isinstance(config, IntegralSMCConfig):
            raise TypeError('config must be an IntegralSMCConfig')
        if not isinstance(reference_model, ThirdOrderReferenceModel):
            raise TypeError(
                'reference_model must be a ThirdOrderReferenceModel'
            )
        values = (
            config.nomoto_time_constant,
            config.nomoto_gain,
            config.derivative_gain,
            config.switching_gain,
            config.lambda_gain,
            config.boundary_layer,
            config.rudder_limit_rad,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('SMC configuration values must be finite')
        if config.nomoto_time_constant <= 0.0:
            raise ValueError('nomoto_time_constant must be positive')
        if config.nomoto_gain == 0.0:
            raise ValueError('nomoto_gain must be nonzero')
        if config.lambda_gain <= 0.0:
            raise ValueError('lambda_gain must be positive')
        if config.boundary_layer <= 0.0:
            raise ValueError('boundary_layer must be positive')
        if config.rudder_limit_rad <= 0.0:
            raise ValueError('rudder_limit_rad must be positive')

        self.config = config
        self.reference_model = reference_model
        self.reset()

    def reset(self):
        """Clear the integral heading-error state."""
        self.integral_error = 0.0

    def update(self, measured_heading, measured_yaw_rate, reference, dt):
        """Return one rudder command for the current heading state."""
        measured_heading = float(measured_heading)
        measured_yaw_rate = float(measured_yaw_rate)
        reference = float(reference)
        dt = float(dt)
        values = (measured_heading, measured_yaw_rate, reference, dt)
        if not all(math.isfinite(value) for value in values):
            raise ValueError('SMC inputs must be finite')
        if dt <= 0.0:
            raise ValueError('dt must be positive')

        target = self.reference_model.value + shortest_angle_difference_rad(
            reference,
            self.reference_model.value,
        )
        desired_heading, desired_rate, desired_acceleration = (
            self.reference_model.update(target, dt)
        )
        heading_error = shortest_angle_difference_rad(
            measured_heading,
            desired_heading,
        )
        rate_error = measured_yaw_rate - desired_rate

        lam = self.config.lambda_gain
        sliding_surface = (
            rate_error
            + 2.0 * lam * heading_error
            + lam**2 * self.integral_error
        )
        reference_rate = (
            desired_rate
            - 2.0 * lam * heading_error
            - lam**2 * self.integral_error
        )
        reference_acceleration = (
            desired_acceleration
            - 2.0 * lam * rate_error
            - lam**2 * heading_error
        )
        smooth_sign = min(
            max(
                sliding_surface / self.config.boundary_layer,
                -1.0,
            ),
            1.0,
        )
        rudder = (
            self.config.nomoto_time_constant
            * reference_acceleration
            + reference_rate
            - self.config.derivative_gain * sliding_surface
            - self.config.switching_gain * smooth_sign
        ) / self.config.nomoto_gain

        self.integral_error += dt * heading_error
        limit = self.config.rudder_limit_rad
        return min(max(rudder, -limit), limit)
