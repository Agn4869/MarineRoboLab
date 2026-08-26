# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Large-tanker 3DOF maneuvering model with shallow-water effects."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class TankerRudderCommand:
    """Store actual rudder angle and propeller shaft speed."""

    rudder_angle_rad: float
    propeller_speed_rpm: float = 80.0


class Tanker3DOF:
    """Adapt the PVS 304.8 m tanker model to acceleration output."""

    def __init__(self, water_depth_m=30.0):
        """Configure water depth above the 18.46 m vessel draft."""
        self.length_m = 304.8
        self.draft_m = 18.46
        self.rudder_limit_rad = math.radians(30.0)
        self.max_propeller_speed_rpm = 90.0
        self.water_depth_m = float(water_depth_m)
        if not math.isfinite(self.water_depth_m):
            raise ValueError('water_depth_m must be finite')
        if self.water_depth_m <= self.draft_m:
            raise ValueError(
                'water_depth_m must be greater than the vessel draft'
            )

    def acceleration(self, velocity_frd, command):
        """Return tanker acceleration for water-relative velocity."""
        velocity = _velocity3(velocity_frd)
        if not isinstance(command, TankerRudderCommand):
            raise TypeError('command must be a TankerRudderCommand')

        rpm = float(command.propeller_speed_rpm)
        rudder = float(command.rudder_angle_rad)
        if not all(math.isfinite(value) for value in (rpm, rudder)):
            raise ValueError('tanker command values must be finite')
        if not 10.0 <= rpm <= self.max_propeller_speed_rpm:
            raise ValueError('propeller_speed_rpm must be in [10, 90]')
        rudder = float(np.clip(
            rudder,
            -self.rudder_limit_rad,
            self.rudder_limit_rad,
        ))

        length = self.length_m
        draft = self.draft_m
        surge, sway, yaw_rate = velocity
        propeller_rps = rpm / 60.0
        sideslip_ratio = (
            0.0 if abs(surge) <= 1e-12 else sway / surge
        )

        depth_ratio = draft / (self.water_depth_m - draft)
        y_uv_depth = 0.0
        if depth_ratio >= 0.8:
            y_uv_depth = -0.85 * (1.0 - 0.8 / depth_ratio)

        thrust_term = (
            -0.00695 / length * surge**2
            - 0.00063 * surge * propeller_rps
            + length * 0.0000354
            * abs(propeller_rps) * propeller_rps
        )
        propeller_flow_squared = (
            0.605 * surge * propeller_rps
            + 38.2 * propeller_rps**2
        )
        if propeller_flow_squared < 0.0:
            raise ValueError('propeller-flow expression became negative')
        propeller_flow = math.sqrt(propeller_flow_squared)

        surge_force = 1.0 / length * (
            -0.0377 * surge**2
            + length * 2.020 * sway * yaw_rate
            + 0.3 * sway**2
            - 0.093 * abs(propeller_flow) * propeller_flow
            * rudder**2
            + 0.152 * abs(propeller_flow) * propeller_flow
            * sideslip_ratio * rudder
            + length * thrust_term * (1.0 - 0.22)
            - 0.0061 * surge**2 * depth_ratio
            + length * 0.387 * sway * yaw_rate * depth_ratio
            + 0.0125 * sway**2 * depth_ratio**2
        )
        sway_force = 1.0 / length * (
            -1.205 * surge * sway
            - 2.400 * abs(sway) * sway
            + 0.208 * abs(propeller_flow) * propeller_flow
            * rudder
            + length * -0.752 * surge * yaw_rate
            - 2.16 * abs(propeller_flow) * propeller_flow
            * abs(sideslip_ratio) * sideslip_ratio * abs(rudder)
            + 0.04 * thrust_term * length
            + length * 0.182 * surge * yaw_rate * depth_ratio
            + y_uv_depth * surge * sway * depth_ratio
            - 1.5 * abs(sway) * sway * depth_ratio
            - 0.191 * abs(propeller_flow) * propeller_flow
            * abs(sideslip_ratio) * sideslip_ratio
            * abs(rudder) * depth_ratio
        )
        yaw_moment_scaled = (
            -0.451 * surge * sway
            + length * -0.300 * abs(sway) * yaw_rate
            - 0.098 * abs(propeller_flow) * propeller_flow
            * rudder
            + length * -0.231 * surge * yaw_rate
            + 0.688 * abs(propeller_flow) * propeller_flow
            * abs(sideslip_ratio) * sideslip_ratio * abs(rudder)
            + length * -0.02 * thrust_term
            + length * -0.047 * surge * yaw_rate * depth_ratio
            - 0.241 * surge * sway * depth_ratio
            + length * -0.120 * abs(sway) * yaw_rate
            * depth_ratio
            + 0.344 * abs(propeller_flow) * propeller_flow
            * abs(sideslip_ratio) * sideslip_ratio
            * abs(rudder) * depth_ratio
        )

        surge_mass = 1.050 - (-0.05) * depth_ratio
        sway_mass = 2.020 - (-0.387) * depth_ratio
        yaw_mass = 0.1232 - (-0.0045) * depth_ratio
        return np.array(
            [
                surge_force / surge_mass,
                sway_force / sway_mass,
                yaw_moment_scaled / (length**2 * yaw_mass),
            ]
        )


def _velocity3(values):
    velocity = np.asarray(values, dtype=float)
    if velocity.shape != (3,):
        raise ValueError(
            f'velocity_frd must have shape (3,), got {velocity.shape}'
        )
    if not np.all(np.isfinite(velocity)):
        raise ValueError('velocity_frd must contain finite values')
    return velocity
