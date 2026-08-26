# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for the migrated ArmsAUV depth ADRC."""

import math

import pytest

from simulation.control.adrc_armsauv import (
    ADRCConfigArmsAUV,
    DepthADRCControllerArmsAUV,
    DepthADRCSigmoidControllerArmsAUV,
    DepthADRCSMCControllerArmsAUV,
)
from simulation.control.command_levels import DepthReference
from simulation.dynamics.armsauv_longitudinal import (
    ArmsAUVLongitudinalModel,
    ArmsAUVLongitudinalState,
)
from simulation.sensors.armsauv import ArmsAUVSensorModel


def test_adrc_holds_output_between_control_updates():
    """The observer should run at 20 Hz while control updates at 5 Hz."""
    controller = DepthADRCControllerArmsAUV()
    observation = ArmsAUVSensorModel().sample(ArmsAUVLongitudinalState())
    reference = DepthReference(desired_depth_m=3.0)

    first = controller.update(reference, observation, dt=0.05)
    second = controller.update(reference, observation, dt=0.05)
    third = controller.update(reference, observation, dt=0.05)

    assert first.stern_angle_rad == 0.0
    assert second.stern_angle_rad == 0.0
    assert third.stern_angle_rad == 0.0
    assert not controller.diagnostics.control_updated

    fourth = controller.update(reference, observation, dt=0.05)

    assert fourth.stern_angle_rad > 0.0
    assert controller.diagnostics.control_updated


def test_adrc_output_respects_stern_limit():
    """Large depth errors must not exceed the mechanical command limit."""
    config = ADRCConfigArmsAUV(stern_limit_rad=math.radians(5.0))
    controller = DepthADRCControllerArmsAUV(config)
    observation = ArmsAUVSensorModel().sample(ArmsAUVLongitudinalState())
    reference = DepthReference(desired_depth_m=20.0)

    command = None
    for _ in range(40):
        command = controller.update(reference, observation, dt=0.05)

    assert command is not None
    assert abs(command.stern_angle_rad) <= config.stern_limit_rad


@pytest.mark.parametrize(
    'controller_class,error_limit_m',
    [
        (DepthADRCControllerArmsAUV, 0.05),
        (DepthADRCSigmoidControllerArmsAUV, 0.20),
        (DepthADRCSMCControllerArmsAUV, 0.05),
    ],
)
def test_adrc_variants_close_the_longitudinal_depth_loop(
    controller_class,
    error_limit_m,
):
    """Every implemented ADRC law should converge on the ArmsAUV model."""
    model = ArmsAUVLongitudinalModel()
    sensors = ArmsAUVSensorModel()
    controller = controller_class()
    reference = DepthReference(desired_depth_m=3.0)
    state = ArmsAUVLongitudinalState()
    maximum_depth = state.depth_m

    for _ in range(1000):
        observation = sensors.sample(state)
        command = controller.update(reference, observation, dt=0.05)
        state = model.step(state, command, dt=0.05)
        maximum_depth = max(maximum_depth, state.depth_m)

    assert maximum_depth > 2.9
    assert abs(reference.desired_depth_m - state.depth_m) < error_limit_m
    assert abs(state.pitch_rad) < math.radians(60.0)
