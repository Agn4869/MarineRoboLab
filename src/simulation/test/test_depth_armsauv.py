# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for the isolated ArmsAUV longitudinal depth-control model."""

import math

import numpy as np

from simulation.control.command_levels import DepthReference
from simulation.control.depth_pid_armsauv import (
    DepthPIDControllerArmsAUV,
)
from simulation.dynamics.armsauv_longitudinal import (
    ArmsAUVCommand,
    ArmsAUVLongitudinalModel,
    ArmsAUVLongitudinalState,
)


def test_longitudinal_model_returns_finite_acceleration():
    """The historical parameter slice should solve one finite step."""
    model = ArmsAUVLongitudinalModel()
    state = ArmsAUVLongitudinalState(surge_m_s=0.4)
    command = ArmsAUVCommand(
        propeller_force_n=2.4,
        stern_angle_rad=math.radians(5.0),
    )

    acceleration = model.acceleration(state, command)

    assert acceleration.shape == (3,)
    assert np.all(np.isfinite(acceleration))


def test_positive_stern_command_produces_a_dive():
    """A positive stern command should increase positive-down depth."""
    model = ArmsAUVLongitudinalModel()
    command = ArmsAUVCommand(
        propeller_force_n=2.4,
        stern_angle_rad=math.radians(8.0),
    )
    state = ArmsAUVLongitudinalState()

    for _ in range(100):
        state = model.step(state, command, dt=0.05)

    assert state.depth_m > 0.0
    assert math.isfinite(state.pitch_rad)


def test_depth_pid_returns_bounded_model_specific_command():
    """The PID baseline should respect the stern-plane limit."""
    controller = DepthPIDControllerArmsAUV(
        kp=0.2,
        ki=0.0,
        kd=0.0,
        stern_limit_rad=0.3,
    )
    reference = DepthReference(desired_depth_m=3.0)
    state = ArmsAUVLongitudinalState(depth_m=1.0)

    command = controller.update(reference, state, dt=0.1)

    assert command.stern_angle_rad > 0.0
    assert command.stern_angle_rad <= 0.3
