# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Lightweight S175 parameter branch exported by a PINN experiment."""

import json
import math

from learning.prediction.model_package import AccelerationPackageMetadata
import numpy as np
from simulation.dynamics.s175_identified_3dof import (
    S175PwmRudderCommand,
)


class S175ParameterPackage3DOF:
    """
    Calculate S175 acceleration from an exported parameter table.

    This class deliberately loads only the interpretable parameter branch.
    It does not claim to execute the neural residual stored in ``best_model.pt``.
    A future full PINN predictor can implement the same ``acceleration`` method
    without changing the simulator or MPC controller.
    """

    def __init__(self, package_dir):
        """Load and validate an exported S175 parameter model package."""
        self.metadata = AccelerationPackageMetadata.load(package_dir)
        parameters_path = self.metadata.file_path(
            'parameters',
            'parameters.json',
        )
        if not parameters_path.exists():
            raise FileNotFoundError(
                f'Missing model parameters: {parameters_path}'
            )
        with parameters_path.open('r', encoding='utf-8') as file:
            payload = json.load(file)

        self.parameters = _flat_parameters(payload)
        parameterization = payload.get('parameterization', {})
        self.pwm_baseline = float(
            parameterization.get('pwm_baseline', 1000.0)
        )
        self.propulsion_feature = str(
            parameterization.get(
                'propulsion_feature',
                'legacy_rpm_times_u',
            )
        )
        _required_parameters(self.parameters)

    @property
    def uses_neural_residual(self):
        """Return false because this adapter executes parameters only."""
        return False

    def acceleration(self, velocity_frd, command):
        """Return ``[u_dot, v_dot, r_dot]`` in the internal FRD convention."""
        velocity = np.asarray(velocity_frd, dtype=float)
        if velocity.shape != (3,):
            raise ValueError(
                'velocity_frd must have shape (3,), '
                f'got {velocity.shape}'
            )
        if not np.all(np.isfinite(velocity)):
            raise ValueError('velocity_frd must contain finite values')
        if not isinstance(command, S175PwmRudderCommand):
            raise TypeError(
                'command must be an S175PwmRudderCommand'
            )

        surge, sway, yaw_rate = velocity
        rudder = float(command.rudder_angle_rad)
        pwm = float(command.pwm_us)
        if not math.isfinite(rudder) or not math.isfinite(pwm):
            raise ValueError('S175 command values must be finite')

        if self.propulsion_feature == 'u_times_pwm_minus_baseline':
            propulsion = surge * (pwm - self.pwm_baseline)
        else:
            propulsion = surge * pwm

        sine = math.sin(rudder)
        cosine = math.cos(rudder)
        x_features = (
            1.0,
            sway**2,
            sway * yaw_rate,
            yaw_rate**2,
            sway**4,
            propulsion,
            surge**2 * sine**2,
        )
        y_features = (
            sway,
            yaw_rate,
            sway**3,
            sway**2 * yaw_rate,
            sway * yaw_rate**2,
            yaw_rate**3,
            surge * yaw_rate,
            surge**2 * sine * cosine,
        )
        n_features = (
            sway,
            yaw_rate,
            sway**3,
            sway**2 * yaw_rate,
            sway * yaw_rate**2,
            yaw_rate**3,
            surge**2 * sine * cosine,
        )

        inv_surge = 1.0 / (
            self._parameter('m') + self._parameter('m_x')
        )
        inv_sway = 1.0 / (
            self._parameter('m') + self._parameter('m_y')
        )
        inv_yaw = 1.0 / (
            self._parameter('I_z') + self._parameter('J')
        )
        surge_acceleration = _weighted_sum(
            x_features,
            self.parameters,
            'A',
            inv_surge,
        )
        sway_acceleration = _weighted_sum(
            y_features,
            self.parameters,
            'B',
            inv_sway,
        )
        yaw_acceleration = _weighted_sum(
            n_features,
            self.parameters,
            'C',
            inv_yaw,
        )
        acceleration = np.array(
            [
                surge_acceleration,
                sway_acceleration,
                yaw_acceleration,
            ]
        )
        if not np.all(np.isfinite(acceleration)):
            raise FloatingPointError(
                'parameter model produced non-finite acceleration'
            )
        return acceleration

    def _parameter(self, name):
        return float(self.parameters[name])


def _flat_parameters(payload):
    flat = payload.get('flat_parameters')
    if isinstance(flat, dict):
        return {name: float(value) for name, value in flat.items()}

    nested = payload.get('parameters', {})
    values = {}
    for name, item in nested.items():
        if isinstance(item, dict) and isinstance(
            item.get('value'),
            (int, float),
        ):
            values[name] = float(item['value'])
        elif isinstance(item, (int, float)):
            values[name] = float(item)
    if not values:
        raise ValueError('parameters.json has no usable parameters')
    return values


def _required_parameters(parameters):
    required = {'m', 'm_x', 'm_y', 'I_z', 'J'}
    required.update(f'A_{index}' for index in range(1, 8))
    required.update(f'B_{index}' for index in range(1, 9))
    required.update(f'C_{index}' for index in range(1, 8))
    missing = sorted(required.difference(parameters))
    if missing:
        raise ValueError(f'missing S175 model parameters: {missing}')


def _weighted_sum(features, parameters, prefix, scale):
    values = (
        float(parameters[f'{prefix}_{index}'])
        for index in range(1, len(features) + 1)
    )
    return sum(
        feature * value * scale
        for feature, value in zip(features, values)
    )
