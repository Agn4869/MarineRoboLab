# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for the ArmsAUV longitudinal extended Kalman filter."""

import math
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from simulation.core.angles import wrap_to_pi
from simulation.dynamics.armsauv_longitudinal import (
    ArmsAUVCommand,
    ArmsAUVLongitudinalModel,
    ArmsAUVLongitudinalState,
)
from simulation.estimation.ekf_armsauv import (
    EKFConfigArmsAUV,
    ExtendedKalmanFilterArmsAUV,
)
from simulation.sensors.armsauv import (
    ArmsAUVSensorModel,
    ArmsAUVSensorSample,
)


def _command_at(time_s):
    if time_s < 6.0:
        stern_deg = 7.0
    elif time_s < 12.0:
        stern_deg = -5.0
    elif time_s < 19.0:
        stern_deg = 9.0
    else:
        stern_deg = -7.0
    return ArmsAUVCommand(
        propeller_force_n=2.4,
        stern_angle_rad=math.radians(stern_deg),
    )


def test_reset_uses_observations_and_explicit_hidden_state_guesses():
    """Reset should not pretend that unmeasured velocities were observed."""
    observation = ArmsAUVSensorSample(
        depth_m=1.2,
        pitch_rad=0.1,
        pitch_rate_rad_s=-0.02,
    )
    estimator = ExtendedKalmanFilterArmsAUV()

    estimate = estimator.reset(
        observation,
        surge_m_s=0.4,
        heave_m_s=-0.1,
    )

    assert estimate.depth_m == observation.depth_m
    assert estimate.pitch_rad == pytest.approx(observation.pitch_rad)
    assert estimate.surge_m_s == 0.4
    assert estimate.heave_m_s == -0.1
    assert estimate.pitch_rate_rad_s == observation.pitch_rate_rad_s
    assert estimate.covariance.flags.writeable is False


def test_filter_handles_pitch_measurement_across_pi_boundary():
    """Equivalent angles on opposite sides of pi need a small innovation."""
    estimator = ExtendedKalmanFilterArmsAUV()
    estimator.reset(
        ArmsAUVSensorSample(1.0, math.pi - 0.01, 0.0)
    )

    estimate = estimator.correct(
        ArmsAUVSensorSample(1.0, -math.pi + 0.01, 0.0)
    )

    assert abs(wrap_to_pi(estimate.pitch_rad - math.pi)) < 0.03


def test_filter_recovers_hidden_velocities_during_excited_maneuver():
    """Nominal dynamics and stern excitation should reveal surge and heave."""
    dt = 0.05
    model = ArmsAUVLongitudinalModel()
    sensors = ArmsAUVSensorModel(
        depth_std_m=0.02,
        pitch_std_rad=math.radians(0.35),
        pitch_rate_std_rad_s=math.radians(0.25),
        seed=7,
    )
    truth = ArmsAUVLongitudinalState(
        depth_m=1.0,
        pitch_rad=math.radians(4.0),
        surge_m_s=0.75,
        heave_m_s=-0.08,
        pitch_rate_rad_s=math.radians(1.0),
    )
    estimator = ExtendedKalmanFilterArmsAUV()
    estimator.reset(
        sensors.sample(truth),
        surge_m_s=0.05,
        heave_m_s=0.0,
    )

    errors = []
    minimum_eigenvalue = math.inf
    for step_index in range(500):
        time_s = step_index * dt
        estimate = estimator.correct(sensors.sample(truth))
        eigenvalues = np.linalg.eigvalsh(estimate.covariance)
        minimum_eigenvalue = min(
            minimum_eigenvalue,
            float(eigenvalues[0]),
        )
        if time_s >= 10.0:
            errors.append(
                [
                    estimate.surge_m_s - truth.surge_m_s,
                    estimate.heave_m_s - truth.heave_m_s,
                ]
            )

        command = _command_at(time_s)
        truth = model.step(truth, command, dt)
        estimator.predict(command, dt)

    rmse = np.sqrt(np.mean(np.asarray(errors) ** 2, axis=0))
    assert rmse[0] < 0.04
    assert rmse[1] < 0.03
    assert minimum_eigenvalue >= -1.0e-12
    assert np.allclose(
        estimator.estimate.covariance,
        estimator.estimate.covariance.T,
        atol=1.0e-12,
    )


def test_filter_rejects_ambiguous_timing_and_invalid_noise():
    """The estimator must be reset and covariance settings must be valid."""
    estimator = ExtendedKalmanFilterArmsAUV()
    command = ArmsAUVCommand()

    with pytest.raises(RuntimeError):
        estimator.predict(command, 0.05)
    with pytest.raises(ValueError):
        EKFConfigArmsAUV(measurement_variances=(0.0, 1.0, 1.0))


def test_command_line_demo_runs_the_migrated_estimator(tmp_path):
    """Both documented depth scenarios should run and create plots."""
    package_root = Path(__file__).parents[1]
    environment = os.environ.copy()
    old_python_path = environment.get('PYTHONPATH', '')
    environment['PYTHONPATH'] = os.pathsep.join(
        value for value in (str(package_root), old_python_path) if value
    )

    for scenario in ('fixed', 'profile'):
        output_plot = tmp_path / f'{scenario}.png'
        result = subprocess.run(
            [
                sys.executable,
                'examples/state_estimation_ekf_armsauv.py',
                '--scenario',
                scenario,
                '--duration-s',
                '1.0',
                '--burn-in-s',
                '0.0',
                '--print-period-s',
                '0.5',
                '--output-plot',
                str(output_plot),
            ],
            cwd=package_root,
            env=environment,
            check=False,
            capture_output=True,
            text=True,
        )

        assert result.returncode == 0, result.stderr
        assert f'scenario={scenario}' in result.stdout
        assert 'tracking_rmse_m=' in result.stdout
        assert 'surge_rmse_m_s=' in result.stdout
        assert 'heave_rmse_m_s=' in result.stdout
        assert output_plot.stat().st_size > 1000
