# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Control allocation for the six-thruster offshore supply vessel."""

import numpy as np

from simulation.dynamics.supply_vessel_3dof import (
    SupplyThrusterCommand,
    SupplyVessel3DOF,
)


class SupplyControlAllocator:
    """Map desired [X, Y, N] into six signed RPM commands."""

    def __init__(self, vessel_model=None):
        """Use the supplied vessel configuration or create the default."""
        self.vessel_model = vessel_model or SupplyVessel3DOF()
        if not isinstance(self.vessel_model, SupplyVessel3DOF):
            raise TypeError('vessel_model must be a SupplyVessel3DOF')

        matrix = self.vessel_model.configuration_matrix
        self._pseudo_inverse = (
            matrix.T @ np.linalg.inv(matrix @ matrix.T)
        )

    def allocate(self, generalized_force_frd):
        """Return bounded thruster RPM for desired [X, Y, N]."""
        force = np.asarray(generalized_force_frd, dtype=float)
        if force.shape != (3,):
            raise ValueError(
                'generalized_force_frd must have shape (3,), '
                f'got {force.shape}'
            )
        if not np.all(np.isfinite(force)):
            raise ValueError(
                'generalized_force_frd must contain finite values'
            )

        signed_squared_rpm = self._pseudo_inverse @ force
        rpm = np.sign(signed_squared_rpm) * np.sqrt(
            np.abs(signed_squared_rpm)
        )
        limits = self.vessel_model.thruster_rpm_limits
        rpm = np.clip(rpm, -limits, limits)
        return SupplyThrusterCommand(tuple(float(value) for value in rpm))
