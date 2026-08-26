# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for the migrated Faheem/APOR bow-wing AUV model."""

import math

import numpy as np
import pytest

from simulation.bow_wing_auv import (
    BowWingAUVCommand,
    BowWingAUVModel,
    BowWingAUVParameters,
    BowWingAUVState,
)


def test_apor_published_coefficients_are_loaded():
    """Default parameters should match the MATLAB Live Script outputs."""
    parameters = BowWingAUVParameters()

    assert parameters.x_dot_u == pytest.approx(-1.3975)
    assert parameters.y_dot_v == pytest.approx(-119.9478)
    assert parameters.z_dot_w == pytest.approx(-125.7926)
    assert parameters.m_dot_q == pytest.approx(-149.8707)
    assert parameters.n_dot_r == pytest.approx(-1124.9)
    assert parameters.z_uuds == pytest.approx(-3.1105)
    assert parameters.m_uudb == pytest.approx(1.8375)


def test_bow_wing_auv_model_returns_finite_acceleration():
    """The APOR model should calculate one finite acceleration vector."""
    model = BowWingAUVModel()
    state = BowWingAUVState(z_m=20.0, surge_m_s=1.3)
    command = BowWingAUVCommand(
        surge_m_s=1.3,
        rudder_angle_rad=math.radians(10.0),
        stern_plane_angle_rad=math.radians(5.0),
    )

    acceleration = model.acceleration(state, command)

    assert acceleration.shape == (4,)
    assert np.all(np.isfinite(acceleration))
    assert abs(acceleration[0]) > 0.0
    assert abs(acceleration[2]) > 0.0
    assert abs(acceleration[3]) > 0.0


def test_fixed_surge_step_preserves_faheem_update_contract():
    """The stepper should lock roll and keep the commanded surge speed."""
    model = BowWingAUVModel()
    state = BowWingAUVState(
        z_m=20.0,
        surge_m_s=0.0,
        heading_rad=0.1,
    )
    command = BowWingAUVCommand(
        surge_m_s=2.6 * 0.5144,
        rudder_angle_rad=math.radians(20.0),
    )

    next_state = model.step(state, command, dt=0.1)

    assert next_state.roll_rad == 0.0
    assert next_state.roll_rate_rad_s == 0.0
    assert next_state.surge_m_s == pytest.approx(command.surge_m_s)
    assert np.all(np.isfinite(next_state.as_array()))


def test_stern_plane_changes_depth_over_multiple_steps():
    """A fixed stern-plane input should move the vertical state."""
    model = BowWingAUVModel()
    speed = 2.8 * 0.514
    command = BowWingAUVCommand(
        surge_m_s=speed,
        stern_plane_angle_rad=math.radians(10.0),
    )
    state = BowWingAUVState(surge_m_s=speed)

    for _ in range(50):
        state = model.step(state, command, dt=0.1)

    assert abs(state.z_m) > 0.0
    assert abs(state.pitch_rad) > 0.0
