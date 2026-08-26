# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Norrbin nonlinear yaw model for a 100 m frigate."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class FrigateRudderCommand:
    """Store the actual frigate rudder angle in radians."""

    rudder_angle_rad: float


class FrigateNorrbin3DOF:
    """Adapt the PVS frigate yaw model to the shared 3DOF interface."""

    def __init__(self, cruise_speed_m_s=6.0):
        """Interpolate Norrbin coefficients for a 5--12 m/s speed."""
        speed = float(cruise_speed_m_s)
        if not math.isfinite(speed) or not 5.0 <= speed <= 12.0:
            raise ValueError('cruise_speed_m_s must be in [5, 12]')

        speed_data = np.array([6.0, 9.0, 12.0])
        gain_data = np.array([0.08, 0.18, 0.23])
        time_constant_data = np.array([20.0, 27.0, 21.0])
        cubic_data = np.array([0.4, 0.6, 0.3])

        self.cruise_speed_m_s = speed
        self.yaw_gain = float(np.interp(
            speed,
            speed_data,
            gain_data,
        ))
        self.yaw_time_constant_s = float(np.interp(
            speed,
            speed_data,
            time_constant_data,
        ))
        self.linear_yaw_coefficient = 1.0
        self.cubic_yaw_coefficient = float(np.interp(
            speed,
            speed_data,
            cubic_data,
        ))
        self.rudder_limit_rad = math.radians(30.0)

    def acceleration(self, velocity_frd, command):
        """Return [u_dot, v_dot, r_dot] for actual rudder angle."""
        velocity = _velocity3(velocity_frd)
        if not isinstance(command, FrigateRudderCommand):
            raise TypeError('command must be a FrigateRudderCommand')
        if not math.isfinite(float(command.rudder_angle_rad)):
            raise ValueError('rudder angle must be finite')

        rudder = float(np.clip(
            command.rudder_angle_rad,
            -self.rudder_limit_rad,
            self.rudder_limit_rad,
        ))
        yaw_rate = velocity[2]
        yaw_acceleration = (
            self.yaw_gain * rudder
            - self.cubic_yaw_coefficient * yaw_rate**3
            - self.linear_yaw_coefficient * yaw_rate
        ) / self.yaw_time_constant_s

        return np.array([0.0, 0.0, yaw_acceleration])


def _velocity3(values):
    velocity = np.asarray(values, dtype=float)
    if velocity.shape != (3,):
        raise ValueError(
            f'velocity_frd must have shape (3,), got {velocity.shape}'
        )
    if not np.all(np.isfinite(velocity)):
        raise ValueError('velocity_frd must contain finite values')
    return velocity
