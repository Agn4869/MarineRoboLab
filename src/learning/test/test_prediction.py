# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for learned-model package interfaces."""

import json

from learning.prediction.model_package import AccelerationPackageMetadata
from learning.prediction.s175_parameter_model import (
    S175ParameterPackage3DOF,
)
import numpy as np
import pytest
from simulation.dynamics.s175_identified_3dof import (
    S175PwmRudderCommand,
)


def _write_package(path, output_order=('u_dot', 'v_dot', 'r_dot')):
    manifest = {
        'model_id': 'test-s175-package',
        'interface': {
            'state_order': ['x', 'y', 'yaw', 'u', 'v', 'r'],
            'control_order': [
                'rudder_rad',
                'rpm',
                'bucket',
                'thrust_n',
                'yaw_disturbance_nm',
            ],
            'output_order': list(output_order),
        },
        'files': {'parameters': 'parameters.json'},
        'runtime': {
            'requires_torch': True,
            'data_coordinate_mapping': {
                'mapping_id': 'v_dataset_to_negative_asv',
            },
        },
    }
    parameters = {
        'parameterization': {
            'pwm_baseline': 1000.0,
            'propulsion_feature': 'u_times_pwm_minus_baseline',
        },
        'flat_parameters': {
            'm': 1.0,
            'm_x': 1.0,
            'm_y': 1.0,
            'I_z': 1.0,
            'J': 1.0,
            **{f'A_{index}': 0.0 for index in range(1, 8)},
            **{f'B_{index}': 0.0 for index in range(1, 9)},
            **{f'C_{index}': 0.0 for index in range(1, 8)},
        },
    }
    parameters['flat_parameters']['A_1'] = 2.0
    (path / 'manifest.json').write_text(
        json.dumps(manifest),
        encoding='utf-8',
    )
    (path / 'parameters.json').write_text(
        json.dumps(parameters),
        encoding='utf-8',
    )


def test_parameter_package_returns_three_accelerations(tmp_path):
    """The lightweight parameter branch should fit the simulator contract."""
    _write_package(tmp_path)
    model = S175ParameterPackage3DOF(tmp_path)

    acceleration = model.acceleration(
        np.array([1.0, 0.0, 0.0]),
        S175PwmRudderCommand(1300.0, 0.0),
    )

    assert acceleration == pytest.approx(np.array([1.0, 0.0, 0.0]))
    assert not model.uses_neural_residual
    assert model.metadata.requires_torch


def test_metadata_rejects_non_acceleration_output(tmp_path):
    """A learned model must not silently change the common output order."""
    _write_package(tmp_path, output_order=('x_next', 'y_next', 'yaw_next'))

    with pytest.raises(ValueError, match='output_order'):
        AccelerationPackageMetadata.load(tmp_path)
