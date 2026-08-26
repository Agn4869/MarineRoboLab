# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for migrated classical marine-control strategies."""

import math

import numpy as np
import pytest

from simulation.control.dynamic_positioning import (
    DynamicPositioningController,
)
from simulation.control.integral_smc import (
    IntegralSlidingModeHeadingController,
    IntegralSMCConfig,
)
from simulation.control.pole_placement import (
    pole_placement_gains,
    PolePlacementConfig,
    PolePlacementPID,
)
from simulation.control.reference_model import ThirdOrderReferenceModel


def test_pole_placement_gains_follow_scalar_plant_formula():
    """Gain calculation should match the Fossen reference equations."""
    config = PolePlacementConfig(
        mass=2.0,
        damping=1.0,
        natural_frequency=3.0,
        damping_ratio=1.0,
    )

    kp, ki, kd = pole_placement_gains(config)

    assert kp == pytest.approx(18.0)
    assert ki == pytest.approx(5.4)
    assert kd == pytest.approx(11.0)


def test_reference_model_limits_desired_rate():
    """Large reference changes should respect the configured rate limit."""
    model = ThirdOrderReferenceModel(
        natural_frequency=1.0,
        damping_ratio=1.0,
        maximum_rate=0.2,
    )

    for _ in range(100):
        model.update(10.0, 0.1)

    assert abs(model.rate) <= 0.2


def test_pole_placement_heading_controller_is_bounded():
    """Pole-placement output should honor its rudder limits."""
    config = PolePlacementConfig(
        mass=4.0,
        damping=1.0,
        natural_frequency=1.0,
        damping_ratio=1.0,
        output_limits=(-0.3, 0.3),
    )
    reference_model = ThirdOrderReferenceModel(1.0, 1.0, 0.2)
    controller = PolePlacementPID(
        config,
        reference_model,
        wrap_angle=True,
    )

    output = controller.update(
        measured_value=math.radians(170.0),
        measured_rate=0.0,
        reference=math.radians(-170.0),
        dt=0.1,
    )

    assert -0.3 <= output <= 0.3


def test_integral_smc_returns_finite_bounded_rudder():
    """Integral SMC should smooth switching inside its boundary layer."""
    config = IntegralSMCConfig(
        nomoto_time_constant=1.0,
        nomoto_gain=0.5,
        derivative_gain=0.5,
        switching_gain=0.1,
        lambda_gain=0.4,
        boundary_layer=0.05,
        rudder_limit_rad=0.4,
    )
    reference_model = ThirdOrderReferenceModel(0.5, 1.0, 0.2)
    controller = IntegralSlidingModeHeadingController(
        config,
        reference_model,
    )

    rudder = controller.update(0.2, 0.05, 0.0, 0.1)

    assert math.isfinite(rudder)
    assert abs(rudder) <= 0.4


def test_dynamic_positioning_returns_body_force_vector():
    """DP should return finite ``[X, Y, N]`` for a full-actuation layer."""
    controller = DynamicPositioningController(
        inertia_matrix=np.diag([10.0, 12.0, 4.0]),
        damping_matrix=np.diag([2.0, 3.0, 1.0]),
        natural_frequency=np.diag([0.2, 0.2, 0.1]),
        damping_ratio=np.diag([1.0, 1.0, 1.0]),
    )

    force = controller.update(
        pose_ned=np.zeros(3),
        velocity_frd=np.zeros(3),
        reference_pose_ned=np.array([5.0, 2.0, 0.2]),
        dt=0.1,
    )

    assert force.shape == (3,)
    assert np.all(np.isfinite(force))
