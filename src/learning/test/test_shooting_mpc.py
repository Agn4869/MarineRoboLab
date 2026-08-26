# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for the readable S175 shooting MPC."""

import math

from learning.control.shooting_mpc import (
    MPCReference3DOF,
    S175ShootingMPC,
    ShootingMPCConfig,
)
import numpy as np
from simulation.core.simulator_3dof import SimulationState3DOF


class _RudderYawModel:
    def acceleration(self, velocity_frd, command):
        return np.array([0.0, 0.0, command.rudder_angle_rad])


def test_shooting_mpc_returns_bounded_rate_limited_command():
    """MPC should expose one actuator command and a finite predicted cost."""
    config = ShootingMPCConfig(
        horizon=4,
        search_iterations=2,
        candidate_count=8,
        rudder_limit_rad=0.3,
        rudder_rate_limit_rad_s=0.2,
    )
    controller = S175ShootingMPC(
        _RudderYawModel(),
        config=config,
        seed=3,
    )
    state = SimulationState3DOF(
        pose_ned=np.zeros(3),
        velocity_frd=np.array([1.0, 0.0, 0.0]),
    )
    reference = MPCReference3DOF(
        north_m=2.0,
        east_m=0.5,
        heading_rad=0.2,
        surge_speed_m_s=1.0,
    )

    result = controller.solve(state, reference, dt=0.1)

    assert math.isfinite(result.predicted_cost)
    assert result.rudder_sequence_rad.shape == (4,)
    assert abs(result.command.rudder_angle_rad) <= 0.02 + 1e-12
    assert abs(result.command.rudder_angle_rad) <= 0.3
