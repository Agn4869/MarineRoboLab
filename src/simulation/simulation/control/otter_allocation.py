# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Allocate desired Otter surge force and yaw moment to twin propellers."""

from dataclasses import dataclass
import math

import numpy as np

from simulation.dynamics.otter_3dof import (
    Otter3DOF,
    TwinThrusterCommand,
)


@dataclass(frozen=True)
class TwinThrusterForces:
    """Store allocated left and right longitudinal thrust forces."""

    left_n: float
    right_n: float


class OtterControlAllocator:
    """Use one Otter model as the authority for actuator parameters."""

    def __init__(self, model):
        """Bind allocation to an existing Otter dynamics model."""
        if not isinstance(model, Otter3DOF):
            raise TypeError('model must be an Otter3DOF')
        self.model = model

    def allocate_forces(self, surge_force_n, yaw_moment_nm):
        """Allocate [X, N] to left and right thrust in FRD signs."""
        surge_force = float(surge_force_n)
        yaw_moment = float(yaw_moment_nm)
        if not math.isfinite(surge_force) or not math.isfinite(yaw_moment):
            raise ValueError('desired force and moment must be finite')

        arm = self.model.thruster_arm
        left = 0.5 * (surge_force + yaw_moment / arm)
        right = 0.5 * (surge_force - yaw_moment / arm)
        return TwinThrusterForces(left_n=left, right_n=right)

    def command_from_force(self, surge_force_n, yaw_moment_nm):
        """Convert desired force and moment into shaft-speed commands."""
        forces = self.allocate_forces(surge_force_n, yaw_moment_nm)
        speeds = np.array(
            [
                self._thrust_to_speed(forces.left_n),
                self._thrust_to_speed(forces.right_n),
            ]
        )
        speeds = np.clip(
            speeds,
            self.model.propeller_speed_min,
            self.model.propeller_speed_max,
        )
        return TwinThrusterCommand(
            left_rad_s=float(speeds[0]),
            right_rad_s=float(speeds[1]),
        )

    def _thrust_to_speed(self, thrust_n):
        if thrust_n >= 0.0:
            coefficient = self.model.thrust_coefficient_forward
            return math.sqrt(thrust_n / coefficient)
        coefficient = self.model.thrust_coefficient_reverse
        return -math.sqrt(-thrust_n / coefficient)
