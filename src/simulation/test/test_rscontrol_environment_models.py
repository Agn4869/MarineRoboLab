# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for deterministic AUV-RSControl disturbance and sensing models."""

from importlib.util import find_spec

import numpy as np
import pytest

from simulation.dynamics.remus100_pvs import Remus100PVSModel
from simulation.environment.jonswap_wave_current import (
    JonswapCurrentField,
)
from simulation.sensors.usv_usbl import USBL


PVS_AVAILABLE = find_spec('python_vehicle_simulator') is not None


def test_jonswap_current_replays_one_seed():
    """Fixed component phases should reproduce the same point currents."""
    field = JonswapCurrentField(
        80.0,
        60.0,
        water_depth_m=40.0,
        amplitude=0.4,
        resolution_m=5.0,
        seed=4,
    )
    positions = np.array([
        [10.0, 20.0, 8.0],
        [55.0, 40.0, 20.0],
    ])
    first = field.sample(positions, time_s=3.0)
    field.reset(seed=4)
    second = field.sample(positions, time_s=3.0)

    assert first.shape == (2, 2)
    assert np.all(np.isfinite(first))
    assert np.allclose(first, second)


def test_usbl_noise_replays_and_preserves_depth_direction():
    """Seeded acoustic estimation should be finite and sign-consistent."""
    sensor = USBL(seed=8)
    relative_position = np.array([20.0, -15.0, -30.0])
    first = sensor.calcPosit(relative_position, idx=1)
    sensor.reset(seed=8)
    second = sensor.calcPosit(relative_position, idx=1)

    assert np.all(np.isfinite(first))
    assert first[2] < 0.0
    assert np.allclose(first, second)


@pytest.mark.skipif(not PVS_AVAILABLE, reason='PVS is optional')
def test_remus100_model_owns_pvs_state_and_controller():
    """The dynamics adapter should expose finite state without RL imports."""
    model = Remus100PVSModel(step_s=0.05)
    model.reset([20.0, 30.0, 15.0], 0.0, propeller_rpm=900.0)
    position, heading = model.step(
        depth_reference_m=16.0,
        heading_reference_rad=0.1,
        propeller_rpm=1000.0,
        duration_s=1.0,
        current_ned_m_s=[0.05, -0.02],
    )

    assert np.all(np.isfinite(position))
    assert np.isfinite(heading)
    assert np.all(np.isfinite(model.velocity_frd))
    assert np.all(np.isfinite(model.actuator_state))
    assert np.all(np.isfinite(model.last_command))
