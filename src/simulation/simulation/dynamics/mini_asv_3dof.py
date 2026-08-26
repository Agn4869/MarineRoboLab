# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Identified ASV-mini 3DOF acceleration model."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class MiniASVCommand:
    """Store rudder, legacy rpm variable and bucket command."""

    rudder_angle_rad: float
    propeller_speed_rpm: float
    bucket_command: float = 0.0


@dataclass(frozen=True)
class MiniASVCoefficients:
    """Store the supplied polynomial identification coefficients."""

    a_11: float = -0.0063
    a_12: float = -0.0452
    a_13: float = -0.3501
    a_14: float = 6.3234e-4
    a_21: float = -0.0452
    a_22: float = -0.0221
    a_23: float = -0.3722
    a_24: float = 1.5492
    a_25: float = 3.9057e-4
    a_31: float = 0.1497
    a_32: float = -9.6419
    a_33: float = -0.0052
    a_34: float = 0.0278
    a_35: float = 2.6258e-4


class MiniASV3DOF:
    """Calculate ASV-mini acceleration from [u, v, r] and commands."""

    def __init__(self, coefficients=None):
        """Create the model from optional coefficient values."""
        self.coefficients = coefficients or MiniASVCoefficients()
        if not isinstance(self.coefficients, MiniASVCoefficients):
            raise TypeError('coefficients must be MiniASVCoefficients')

    def acceleration(self, velocity_frd, command):
        """Return [u_dot, v_dot, r_dot] in SI state-rate units."""
        velocity = np.asarray(velocity_frd, dtype=float)
        if velocity.shape != (3,):
            raise ValueError(
                'velocity_frd must have shape (3,), '
                f'got {velocity.shape}'
            )
        if not np.all(np.isfinite(velocity)):
            raise ValueError('velocity_frd must contain finite values')
        if not isinstance(command, MiniASVCommand):
            raise TypeError('command must be a MiniASVCommand')

        command_values = (
            command.rudder_angle_rad,
            command.propeller_speed_rpm,
            command.bucket_command,
        )
        if not all(
            math.isfinite(float(value))
            for value in command_values
        ):
            raise ValueError('command values must be finite')

        surge, sway, yaw_rate = velocity
        rudder = float(command.rudder_angle_rad)
        rpm = float(command.propeller_speed_rpm)
        bucket = float(command.bucket_command)
        c = self.coefficients

        surge_acceleration_model = (
            c.a_11 * surge**2
            + c.a_12 * sway**2
            + c.a_13 * yaw_rate**2
            + c.a_14 * rpm**2 * math.cos(rudder)
        )
        surge_acceleration_bucket = (
            5.8591e-8 * rpm**2
            - 1.769e-6 * rpm * bucket
            + 2.4033e-6 * bucket**2
        )
        surge_acceleration = (
            surge_acceleration_model
            - surge_acceleration_bucket
        )
        sway_acceleration = (
            c.a_21 * sway
            + c.a_22 * sway * abs(sway)
            + c.a_23 * yaw_rate
            + c.a_24 * yaw_rate * abs(yaw_rate)
            + c.a_25 * rpm**2 * math.sin(rudder)
        )
        yaw_acceleration = (
            c.a_31 * yaw_rate
            + c.a_32 * yaw_rate * abs(yaw_rate)
            + c.a_33 * sway
            + c.a_34 * sway * abs(sway)
            + c.a_35 * rpm**2 * math.sin(rudder)
        )

        return np.array(
            [
                surge_acceleration,
                sway_acceleration,
                yaw_acceleration,
            ]
        )
