# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for the minimal ArmsAUV simulated sensor model."""

import math

import pytest

from simulation.dynamics.armsauv_longitudinal import (
    ArmsAUVLongitudinalState,
)
from simulation.sensors.armsauv import ArmsAUVSensorModel


def test_zero_noise_sensor_model_returns_truth():
    """Zero-noise observations should exactly match the truth state."""
    state = ArmsAUVLongitudinalState(
        depth_m=2.0,
        pitch_rad=0.2,
        pitch_rate_rad_s=-0.1,
    )

    sample = ArmsAUVSensorModel().sample(state)

    assert sample.depth_m == state.depth_m
    assert sample.pitch_rad == pytest.approx(state.pitch_rad)
    assert sample.pitch_rate_rad_s == state.pitch_rate_rad_s


def test_sensor_noise_is_reproducible_with_a_seed():
    """Equal seeds should produce equal observation sequences."""
    state = ArmsAUVLongitudinalState(depth_m=1.0)
    kwargs = {
        'depth_std_m': 0.02,
        'pitch_std_rad': math.radians(0.5),
        'pitch_rate_std_rad_s': math.radians(0.2),
        'seed': 7,
    }
    first = ArmsAUVSensorModel(**kwargs)
    second = ArmsAUVSensorModel(**kwargs)

    assert first.sample(state) == second.sample(state)
    assert first.sample(state) == second.sample(state)


def test_sensor_model_rejects_negative_standard_deviation():
    """Noise standard deviations cannot be negative."""
    with pytest.raises(ValueError):
        ArmsAUVSensorModel(depth_std_m=-0.1)
