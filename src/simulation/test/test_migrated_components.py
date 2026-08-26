# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for selectively migrated ASV models and algorithms."""

import math

import numpy as np
import pytest

from simulation.control.pid import PIDController
from simulation.core.simulator_3dof import (
    PlanarSimulator3DOF,
    SimulationState3DOF,
)
from simulation.dynamics.mini_asv_3dof import (
    MiniASV3DOF,
    MiniASVCommand,
)
from simulation.environment.current import ConstantCurrentNED
from simulation.guidance.alos import AdaptiveLineOfSightGuidance
from simulation.planning.waypoint_path import PathSegment, Waypoint
from simulation.sensors.compass import CompassNoiseConfig, CompassSensor


def _northbound_segment():
    return PathSegment(
        start=Waypoint(0.0, 0.0),
        end=Waypoint(100.0, 0.0),
    )


def test_alos_steers_back_and_updates_sideslip_estimate():
    """ALOS should correct eastward error and adapt its sideslip state."""
    guidance = AdaptiveLineOfSightGuidance(
        lookahead_distance_m=10.0,
        adaptive_gain=0.04,
    )

    command = guidance.calculate(
        position_ne=np.array([20.0, 10.0]),
        segment=_northbound_segment(),
        dt=0.1,
    )

    assert command.cross_track_error_m == pytest.approx(10.0)
    assert command.desired_course_rad < 0.0
    assert command.estimated_sideslip_rad < 0.0


def test_alos_gate_can_hold_sideslip_estimate():
    """An adaptation gate should freeze estimation far from the path."""
    guidance = AdaptiveLineOfSightGuidance(
        lookahead_distance_m=10.0,
        adaptive_gain=0.04,
        adaptive_gate_m=1.0,
    )

    command = guidance.calculate(
        position_ne=np.array([20.0, 10.0]),
        segment=_northbound_segment(),
        dt=0.1,
    )

    assert command.estimated_sideslip_rad == pytest.approx(0.0)


def test_constant_current_transforms_from_ned_to_frd():
    """An eastward current should rotate with vessel heading."""
    current = ConstantCurrentNED(
        speed_m_s=2.0,
        direction_heading_rad=math.pi / 2.0,
    )

    np.testing.assert_allclose(
        current.velocity_ned(),
        np.array([0.0, 2.0, 0.0]),
        atol=1e-12,
    )
    np.testing.assert_allclose(
        current.velocity_frd(vessel_heading_rad=0.0),
        np.array([0.0, 2.0, 0.0]),
        atol=1e-12,
    )
    np.testing.assert_allclose(
        current.velocity_frd(vessel_heading_rad=math.pi / 2.0),
        np.array([2.0, 0.0, 0.0]),
        atol=1e-12,
    )


def test_compass_noise_and_bias_are_reproducible():
    """Equal compass seeds should produce equal measurements."""
    config = CompassNoiseConfig(
        noise_seed=1,
        bias_seed=2,
        bias_deg=3.0,
    )
    first = CompassSensor(config)
    second = CompassSensor(config)

    first_measurement = first.measure_heading_rad(0.2, 0.0, 0.1)
    second_measurement = second.measure_heading_rad(0.2, 0.0, 0.1)

    assert first_measurement == pytest.approx(second_measurement)
    assert first.bias_deg == pytest.approx(3.0)
    assert first.noise_deg != pytest.approx(0.0)


def test_mini_asv_model_runs_in_shared_simulator():
    """The migrated ASV-mini model should use the shared 3DOF stepper."""
    model = MiniASV3DOF()
    simulator = PlanarSimulator3DOF(model)
    state = SimulationState3DOF(
        pose_ned=np.zeros(3),
        velocity_frd=np.zeros(3),
    )
    command = MiniASVCommand(
        rudder_angle_rad=0.0,
        propeller_speed_rpm=4.0,
    )

    acceleration = model.acceleration(state.velocity_frd, command)
    next_state = simulator.step(state, command, dt=0.1)

    assert acceleration[0] > 0.0
    np.testing.assert_allclose(
        next_state.velocity_frd,
        0.1 * acceleration,
    )


def test_pid_derivative_filter_reduces_derivative_kick():
    """The optional first-order filter should reduce a sudden D term."""
    controller = PIDController(
        kp=0.0,
        kd=1.0,
        derivative_filter_n=10.0,
    )

    assert controller.update(0.0, 0.01) == pytest.approx(0.0)
    filtered_output = controller.update(1.0, 0.01)

    assert filtered_output == pytest.approx(10.0)
    assert filtered_output < 100.0
