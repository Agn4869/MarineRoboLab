# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Three-DOF offshore supply vessel with six RPM-controlled thrusters."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class SupplyThrusterCommand:
    """Store six actual thruster speeds in the original PVS order."""

    thruster_rpm: tuple[float, float, float, float, float, float]


class SupplyVessel3DOF:
    """Adapt the PVS 76.2 m supply-vessel model to acceleration output."""

    def __init__(self):
        """Construct mass, damping and thruster configuration matrices."""
        mass_kg = 6000.0e3
        gravity = 9.81
        self.length_m = 76.2
        self.thruster_rpm_limits = np.array(
            [250.0, 250.0, 250.0, 250.0, 160.0, 160.0]
        )

        thrust_coefficients = np.diag(
            [3.2, 3.2, 3.2, 3.2, 31.2, 31.2]
        )
        thruster_geometry = np.array(
            [
                [0.0, 0.0, 0.0, 0.0, 1.0, 1.0],
                [1.0, 1.0, 1.0, 1.0, 0.0, 0.0],
                [30.0, 22.0, -22.0, -30.0, -8.0, 8.0],
            ]
        )
        self.configuration_matrix = (
            thruster_geometry @ thrust_coefficients
        )

        scaling_inverse = np.diag([1.0, 1.0, self.length_m])
        mass_bis = np.array(
            [
                [1.1274, 0.0, 0.0],
                [0.0, 1.8902, -0.0744],
                [0.0, -0.0744, 0.1278],
            ]
        )
        damping_bis = np.array(
            [
                [0.0358, 0.0, 0.0],
                [0.0, 0.1183, -0.0124],
                [0.0, -0.0041, 0.0308],
            ]
        )
        self.mass_matrix = (
            mass_kg
            * scaling_inverse
            @ mass_bis
            @ scaling_inverse
        )
        self.mass_inverse = np.linalg.inv(self.mass_matrix)
        self.damping_matrix = (
            mass_kg
            * math.sqrt(gravity / self.length_m)
            * scaling_inverse
            @ damping_bis
            @ scaling_inverse
        )

    def acceleration(self, velocity_frd, command):
        """Return acceleration from water-relative velocity and RPMs."""
        velocity = _velocity3(velocity_frd)
        if not isinstance(command, SupplyThrusterCommand):
            raise TypeError('command must be a SupplyThrusterCommand')

        rpm = np.asarray(command.thruster_rpm, dtype=float)
        if rpm.shape != (6,):
            raise ValueError('thruster_rpm must contain six values')
        if not np.all(np.isfinite(rpm)):
            raise ValueError('thruster_rpm must contain finite values')

        actual_rpm = np.clip(
            rpm,
            -self.thruster_rpm_limits,
            self.thruster_rpm_limits,
        )
        signed_squared_rpm = np.abs(actual_rpm) * actual_rpm
        generalized_force = (
            self.configuration_matrix @ signed_squared_rpm
        )
        damping_force = self.damping_matrix @ velocity
        return self.mass_inverse @ (
            generalized_force - damping_force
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
