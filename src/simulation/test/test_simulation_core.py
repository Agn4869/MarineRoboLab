# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for the shared 3DOF kinematics, integration and simulation loop."""

import numpy as np

from simulation.core.simulator_3dof import (
    forward_euler,
    PlanarSimulator3DOF,
    pose_derivative_ned,
    run_fixed_command,
    SimulationState3DOF,
    state_to_ros,
)
from simulation.dynamics.otter_3dof import (
    Otter3DOF,
    TwinThrusterCommand,
    VesselState,
)
from simulation.dynamics.s175_identified_3dof import (
    ActiveS175Model,
    S175PwmRudderCommand,
)


def test_ned_kinematics_at_zero_heading():
    """FRD surge and sway should map directly to north and east at zero."""
    derivative = pose_derivative_ned(
        pose_ned=np.array([0.0, 0.0, 0.0]),
        velocity_frd=np.array([1.0, 2.0, 0.1]),
    )

    np.testing.assert_allclose(
        derivative,
        np.array([1.0, 2.0, 0.1]),
    )


def test_forward_euler_advances_one_step():
    """Forward Euler should add dt times the derivative."""
    result = forward_euler(
        value=np.array([1.0, 2.0]),
        derivative=np.array([3.0, -1.0]),
        dt=0.5,
    )

    np.testing.assert_allclose(
        result,
        np.array([2.5, 1.5]),
    )


def test_s175_acceleration_model_can_run_in_shared_stepper():
    """The active S175 acceleration model should advance planar state."""
    stepper = PlanarSimulator3DOF(
        ActiveS175Model()
    )
    state = SimulationState3DOF(
        pose_ned=np.zeros(3),
        velocity_frd=np.zeros(3),
    )
    command = S175PwmRudderCommand(
        pwm_us=1500.0,
        rudder_angle_rad=0.0,
    )

    next_state = stepper.step(state, command, dt=0.01)

    np.testing.assert_allclose(
        next_state.pose_ned,
        np.zeros(3),
    )
    np.testing.assert_allclose(
        next_state.velocity_frd,
        np.array([0.015641, 0.0, 0.0]),
    )

    pose_enu, velocity_flu = state_to_ros(next_state)

    np.testing.assert_allclose(
        pose_enu,
        np.array([0.0, 0.0, np.pi / 2.0]),
    )
    np.testing.assert_allclose(
        velocity_flu,
        np.array([0.015641, 0.0, 0.0]),
    )


def test_fixed_command_loop_accepts_otter_step_model():
    """The shared loop should run an Otter model with actuator state."""
    model = Otter3DOF()
    initial_state = VesselState(
        pose_ned=np.zeros(3),
        velocity_frd=np.zeros(3),
        propeller_speed=np.zeros(2),
    )
    command = TwinThrusterCommand(
        left_rad_s=80.0,
        right_rad_s=80.0,
    )

    history = run_fixed_command(
        step_model=model,
        initial_state=initial_state,
        command=command,
        dt=0.01,
        step_count=2,
    )

    assert len(history) == 3
    np.testing.assert_allclose(
        history[1].propeller_speed,
        np.array([8.0, 8.0]),
    )
    assert history[2].velocity_frd[0] > 0.0
