# Copyright 2026 WangHR
# Licensed under the MIT License.

"""
Five-state extended Kalman filter for the ArmsAUV longitudinal model.

The filter state is ``x = [z, theta, u, w, q]``. The simulated depth sensor
and IMU provide ``y = [z, theta, q]``; surge ``u`` and heave ``w`` are inferred
from the known command, the longitudinal dynamics, and changes in measured
depth and pitch.

This module contains only estimator mathematics. ROS message conversion and
real sensor drivers belong outside this module.
"""

from dataclasses import dataclass
import math

import numpy as np

from simulation.core.angles import wrap_to_pi
from simulation.dynamics.armsauv_longitudinal import (
    ArmsAUVCommand,
    ArmsAUVLongitudinalModel,
    ArmsAUVLongitudinalState,
)
from simulation.sensors.armsauv import ArmsAUVSensorSample


_STATE_SIZE = 5
_MEASUREMENT_INDICES = (0, 1, 4)


def _validated_diagonal(values, size, name, strictly_positive=False):
    """Return one finite covariance or finite-difference diagonal."""
    try:
        result = tuple(float(value) for value in values)
    except TypeError as error:
        raise TypeError(f'{name} must be an iterable') from error
    if len(result) != size:
        raise ValueError(f'{name} must contain {size} values')
    if not all(math.isfinite(value) for value in result):
        raise ValueError(f'{name} values must be finite')
    lower_bound_ok = (
        all(value > 0.0 for value in result)
        if strictly_positive
        else all(value >= 0.0 for value in result)
    )
    if not lower_bound_ok:
        comparison = 'positive' if strictly_positive else 'non-negative'
        raise ValueError(f'{name} values must be {comparison}')
    return result


@dataclass(frozen=True)
class EKFConfigArmsAUV:
    """
    Store model-specific diagonal EKF covariance settings.

    Process entries are variance growth rates per second. Measurement entries
    should match the configured sensor noise variances.
    """

    initial_variances: tuple = (
        0.05**2,
        math.radians(1.0) ** 2,
        0.6**2,
        0.3**2,
        math.radians(2.0) ** 2,
    )
    process_variance_rates: tuple = (
        0.002**2,
        math.radians(0.05) ** 2,
        0.04**2,
        0.04**2,
        math.radians(0.5) ** 2,
    )
    measurement_variances: tuple = (
        0.02**2,
        math.radians(0.35) ** 2,
        math.radians(0.25) ** 2,
    )
    finite_difference_steps: tuple = (
        1.0e-5,
        1.0e-5,
        1.0e-4,
        1.0e-4,
        1.0e-5,
    )

    def __post_init__(self):
        """Validate dimensions and values once at construction time."""
        object.__setattr__(
            self,
            'initial_variances',
            _validated_diagonal(
                self.initial_variances,
                _STATE_SIZE,
                'initial_variances',
            ),
        )
        object.__setattr__(
            self,
            'process_variance_rates',
            _validated_diagonal(
                self.process_variance_rates,
                _STATE_SIZE,
                'process_variance_rates',
            ),
        )
        object.__setattr__(
            self,
            'measurement_variances',
            _validated_diagonal(
                self.measurement_variances,
                len(_MEASUREMENT_INDICES),
                'measurement_variances',
                strictly_positive=True,
            ),
        )
        object.__setattr__(
            self,
            'finite_difference_steps',
            _validated_diagonal(
                self.finite_difference_steps,
                _STATE_SIZE,
                'finite_difference_steps',
                strictly_positive=True,
            ),
        )


@dataclass(frozen=True)
class StateEstimateArmsAUV:
    """Expose one ArmsAUV state estimate and its 5-by-5 covariance."""

    depth_m: float
    pitch_rad: float
    surge_m_s: float
    heave_m_s: float
    pitch_rate_rad_s: float
    covariance: np.ndarray

    def __post_init__(self):
        """Protect callers from invalid values and covariance mutation."""
        values = (
            self.depth_m,
            self.pitch_rad,
            self.surge_m_s,
            self.heave_m_s,
            self.pitch_rate_rad_s,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('ArmsAUV estimate values must be finite')
        if self.depth_m < 0.0:
            raise ValueError('depth_m must be non-negative')

        covariance = np.asarray(self.covariance, dtype=float).copy()
        if covariance.shape != (_STATE_SIZE, _STATE_SIZE):
            raise ValueError('covariance must have shape (5, 5)')
        if not np.all(np.isfinite(covariance)):
            raise ValueError('covariance values must be finite')
        covariance.setflags(write=False)
        object.__setattr__(self, 'covariance', covariance)


class ExtendedKalmanFilterArmsAUV:
    """
    Estimate the ArmsAUV longitudinal state from three observations.

    Call ``correct`` with the current observation before computing control.
    After applying the returned control command to the plant, call ``predict``
    with that same applied command and time step.
    """

    def __init__(self, config=None):
        """Create an uninitialized filter for the nominal ArmsAUV model."""
        if config is None:
            config = EKFConfigArmsAUV()
        if not isinstance(config, EKFConfigArmsAUV):
            raise TypeError('config must be an EKFConfigArmsAUV')

        self.config = config
        self._model = ArmsAUVLongitudinalModel()
        self._state_vector = None
        self._covariance = None
        self._measurement_matrix = np.zeros(
            (len(_MEASUREMENT_INDICES), _STATE_SIZE),
            dtype=float,
        )
        self._measurement_matrix[
            np.arange(len(_MEASUREMENT_INDICES)),
            _MEASUREMENT_INDICES,
        ] = 1.0
        self._process_variance_rate = np.diag(
            self.config.process_variance_rates
        )
        self._measurement_covariance = np.diag(
            self.config.measurement_variances
        )

    def reset(self, observation, surge_m_s=0.0, heave_m_s=0.0):
        """Initialize measured states and explicit hidden-speed guesses."""
        self._require_observation(observation)
        surge_m_s = self._finite(surge_m_s, 'surge_m_s')
        heave_m_s = self._finite(heave_m_s, 'heave_m_s')
        self._state_vector = np.array(
            [
                max(0.0, observation.depth_m),
                wrap_to_pi(observation.pitch_rad),
                surge_m_s,
                heave_m_s,
                observation.pitch_rate_rad_s,
            ],
            dtype=float,
        )
        self._covariance = np.diag(self.config.initial_variances)
        return self.estimate

    def correct(self, observation):
        """Fuse the current depth, pitch, and pitch-rate observation."""
        self._require_initialized()
        self._require_observation(observation)
        measurement = np.array(
            [
                observation.depth_m,
                wrap_to_pi(observation.pitch_rad),
                observation.pitch_rate_rad_s,
            ],
            dtype=float,
        )
        innovation = measurement - (
            self._measurement_matrix @ self._state_vector
        )
        innovation[1] = wrap_to_pi(innovation[1])

        innovation_covariance = (
            self._measurement_matrix
            @ self._covariance
            @ self._measurement_matrix.T
            + self._measurement_covariance
        )
        kalman_gain = np.linalg.solve(
            innovation_covariance,
            self._measurement_matrix @ self._covariance,
        ).T
        self._state_vector = (
            self._state_vector + kalman_gain @ innovation
        )
        self._state_vector[0] = max(0.0, self._state_vector[0])
        self._state_vector[1] = wrap_to_pi(self._state_vector[1])

        # Joseph form preserves covariance symmetry and positive semidefiniteness.
        identity_minus_kh = (
            np.eye(_STATE_SIZE)
            - kalman_gain @ self._measurement_matrix
        )
        self._covariance = (
            identity_minus_kh
            @ self._covariance
            @ identity_minus_kh.T
            + kalman_gain
            @ self._measurement_covariance
            @ kalman_gain.T
        )
        self._finish_update()
        return self.estimate

    def predict(self, command, dt):
        """Propagate the estimate with the command actually applied."""
        self._require_initialized()
        if not isinstance(command, ArmsAUVCommand):
            raise TypeError('command must be an ArmsAUVCommand')
        dt = self._finite(dt, 'dt')
        if dt <= 0.0:
            raise ValueError('dt must be positive')

        predicted_state = self._transition(
            self._state_vector,
            command,
            dt,
        )
        transition_jacobian = self._transition_jacobian(
            self._state_vector,
            command,
            dt,
        )
        self._state_vector = predicted_state
        self._covariance = (
            transition_jacobian
            @ self._covariance
            @ transition_jacobian.T
            + self._process_variance_rate * dt
        )
        self._finish_update()
        return self.estimate

    @property
    def estimate(self):
        """Return an immutable snapshot of state and covariance."""
        self._require_initialized()
        return StateEstimateArmsAUV(
            depth_m=self._state_vector[0],
            pitch_rad=self._state_vector[1],
            surge_m_s=self._state_vector[2],
            heave_m_s=self._state_vector[3],
            pitch_rate_rad_s=self._state_vector[4],
            covariance=self._covariance,
        )

    def _transition(self, vector, command, dt):
        state = ArmsAUVLongitudinalState(
            depth_m=max(0.0, vector[0]),
            pitch_rad=wrap_to_pi(vector[1]),
            surge_m_s=vector[2],
            heave_m_s=vector[3],
            pitch_rate_rad_s=vector[4],
        )
        next_state = self._model.step(state, command, dt)
        return np.array(
            [
                next_state.depth_m,
                next_state.pitch_rad,
                next_state.surge_m_s,
                next_state.heave_m_s,
                next_state.pitch_rate_rad_s,
            ],
            dtype=float,
        )

    def _transition_jacobian(self, vector, command, dt):
        """Linearize numerically without a negative-depth perturbation."""
        base = self._transition(vector, command, dt)
        jacobian = np.empty((_STATE_SIZE, _STATE_SIZE), dtype=float)
        for index, step in enumerate(self.config.finite_difference_steps):
            perturbed = vector.copy()
            perturbed[index] += step
            difference = self._transition(perturbed, command, dt) - base
            difference[1] = wrap_to_pi(difference[1])
            jacobian[:, index] = difference / step
        return jacobian

    def _finish_update(self):
        self._covariance = 0.5 * (
            self._covariance + self._covariance.T
        )
        if not np.all(np.isfinite(self._state_vector)):
            raise FloatingPointError('EKF state must remain finite')
        if not np.all(np.isfinite(self._covariance)):
            raise FloatingPointError('EKF covariance must remain finite')

    def _require_initialized(self):
        if self._state_vector is None:
            raise RuntimeError('reset() must be called before correct/predict')

    @staticmethod
    def _require_observation(observation):
        if not isinstance(observation, ArmsAUVSensorSample):
            raise TypeError('observation must be an ArmsAUVSensorSample')

    @staticmethod
    def _finite(value, name):
        value = float(value)
        if not math.isfinite(value):
            raise ValueError(f'{name} must be finite')
        return value
