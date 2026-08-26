# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for runtime model-stability monitoring."""

import numpy as np
import pytest

from simulation.core.stability import (
    ModelStabilityError,
    ModelStabilityMonitor3DOF,
    ModelStabilityWarning,
)


def test_velocity_limit_raises_with_step_and_time():
    """A hard velocity limit should stop the simulation immediately."""
    monitor = ModelStabilityMonitor3DOF(
        velocity_limits_frd=(1.0, 1.0, 1.0),
    )

    with pytest.raises(
        ModelStabilityError,
        match=r'step 1, t=0.100000 s.*surge velocity',
    ):
        monitor.observe(
            velocity_frd=np.array([1.1, 0.0, 0.0]),
            acceleration_frd=np.zeros(3),
            dt=0.1,
        )


def test_nonfinite_acceleration_is_reported():
    """Non-finite acceleration should be reported before integration."""
    monitor = ModelStabilityMonitor3DOF(
        velocity_limits_frd=(1.0, 1.0, 1.0),
    )

    with pytest.raises(ModelStabilityError, match='NaN or infinity'):
        monitor.observe(
            velocity_frd=np.zeros(3),
            acceleration_frd=np.array([np.nan, 0.0, 0.0]),
            dt=0.1,
        )


def test_warning_action_reports_without_raising():
    """Warning mode should report a violation and allow continuation."""
    monitor = ModelStabilityMonitor3DOF(
        velocity_limits_frd=(1.0, 1.0, 1.0),
        action='warn',
    )

    with pytest.warns(ModelStabilityWarning, match='sway velocity'):
        monitor.observe(
            velocity_frd=np.array([0.0, 1.1, 0.0]),
            acceleration_frd=np.zeros(3),
            dt=0.1,
        )


def test_repeated_fast_growth_is_detected():
    """Several unusually fast growth steps should trigger an alarm."""
    monitor = ModelStabilityMonitor3DOF(
        velocity_limits_frd=(10.0, 10.0, 10.0),
        growth_factor=1.5,
        growth_steps=2,
        growth_start_ratio=0.01,
    )

    monitor.observe(np.array([0.1, 0.0, 0.0]), np.zeros(3), 0.1)
    monitor.observe(np.array([0.2, 0.0, 0.0]), np.zeros(3), 0.1)

    with pytest.raises(ModelStabilityError, match='consecutive steps'):
        monitor.observe(
            np.array([0.4, 0.0, 0.0]),
            np.zeros(3),
            0.1,
        )
