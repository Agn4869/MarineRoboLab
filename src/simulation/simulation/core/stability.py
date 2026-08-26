# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Runtime stability checks for planar vessel simulations."""

import warnings

import numpy as np

from simulation.core.validation import validated_scalar


_VELOCITY_NAMES = (
    'surge velocity u',
    'sway velocity v',
    'yaw rate r',
)
_VELOCITY_UNITS = ('m/s', 'm/s', 'rad/s')
_ACCELERATION_NAMES = (
    'surge acceleration u_dot',
    'sway acceleration v_dot',
    'yaw acceleration r_dot',
)
_ACCELERATION_UNITS = ('m/s^2', 'm/s^2', 'rad/s^2')


class ModelStabilityError(RuntimeError):
    """Report that a simulation has crossed a configured safety limit."""


class ModelStabilityWarning(RuntimeWarning):
    """Warn that a simulation has crossed a configured safety limit."""


class ModelStabilityMonitor3DOF:
    """Observe 3DOF velocity and acceleration during fixed-step simulation."""

    def __init__(
        self,
        velocity_limits_frd,
        acceleration_limits_frd=(None, None, None),
        growth_factor=1.5,
        growth_steps=5,
        growth_start_ratio=0.1,
        action='raise',
    ):
        """Configure hard limits and repeated-growth detection."""
        self.velocity_limits_frd = _limit_vector(
            velocity_limits_frd,
            'velocity_limits_frd',
        )
        self.acceleration_limits_frd = _limit_vector(
            acceleration_limits_frd,
            'acceleration_limits_frd',
        )

        self.growth_factor = validated_scalar(
            growth_factor,
            'growth_factor',
        )
        if self.growth_factor <= 1.0:
            raise ValueError('growth_factor must be greater than 1')

        if not isinstance(growth_steps, int) or growth_steps < 1:
            raise ValueError('growth_steps must be a positive integer')
        self.growth_steps = growth_steps

        self.growth_start_ratio = validated_scalar(
            growth_start_ratio,
            'growth_start_ratio',
        )
        if self.growth_start_ratio < 0.0:
            raise ValueError('growth_start_ratio must be non-negative')

        if action not in ('raise', 'warn'):
            raise ValueError("action must be 'raise' or 'warn'")
        self.action = action
        self.reset()

    def reset(self):
        """Clear elapsed time, growth history and emitted warning keys."""
        self.step_index = 0
        self.time_s = 0.0
        self._previous_velocity_ratio = None
        self._consecutive_growth_steps = 0
        self._reported_warning_keys = set()

    def observe(self, velocity_frd, acceleration_frd, dt):
        """Check one completed simulation step and report instability."""
        dt = validated_scalar(dt, 'dt')
        if dt <= 0.0:
            raise ValueError('dt must be finite and positive')

        velocity = _vector3(velocity_frd, 'velocity_frd')
        acceleration = _vector3(
            acceleration_frd,
            'acceleration_frd',
        )
        self.step_index += 1
        self.time_s += dt

        if not np.all(np.isfinite(velocity)):
            self._report(
                'nonfinite_velocity',
                'velocity contains NaN or infinity',
            )
            self._previous_velocity_ratio = None
            return

        if not np.all(np.isfinite(acceleration)):
            self._report(
                'nonfinite_acceleration',
                'acceleration contains NaN or infinity',
            )
            self._previous_velocity_ratio = None
            return

        self._check_components(
            values=velocity,
            limits=self.velocity_limits_frd,
            names=_VELOCITY_NAMES,
            units=_VELOCITY_UNITS,
            key_prefix='velocity',
        )
        self._check_components(
            values=acceleration,
            limits=self.acceleration_limits_frd,
            names=_ACCELERATION_NAMES,
            units=_ACCELERATION_UNITS,
            key_prefix='acceleration',
        )
        self._check_repeated_growth(velocity)

    def _check_components(
        self,
        values,
        limits,
        names,
        units,
        key_prefix,
    ):
        for index, (value, limit) in enumerate(zip(values, limits)):
            if abs(value) > limit:
                self._report(
                    f'{key_prefix}_{index}',
                    f'{names[index]}={value:.6g} {units[index]} '
                    f'exceeded limit {limit:.6g} {units[index]}',
                )

    def _check_repeated_growth(self, velocity):
        finite_limits = np.isfinite(self.velocity_limits_frd)
        if not np.any(finite_limits):
            return

        ratios = np.zeros(3, dtype=float)
        ratios[finite_limits] = (
            np.abs(velocity[finite_limits])
            / self.velocity_limits_frd[finite_limits]
        )
        velocity_ratio = float(np.max(ratios))

        is_fast_growth = (
            self._previous_velocity_ratio is not None
            and velocity_ratio >= self.growth_start_ratio
            and velocity_ratio
            > self._previous_velocity_ratio * self.growth_factor
        )
        if is_fast_growth:
            self._consecutive_growth_steps += 1
        else:
            self._consecutive_growth_steps = 0

        if self._consecutive_growth_steps >= self.growth_steps:
            dominant_index = int(np.argmax(ratios))
            self._report(
                'repeated_velocity_growth',
                f'{_VELOCITY_NAMES[dominant_index]} grew faster than '
                f'{self.growth_factor:.3g}x for '
                f'{self._consecutive_growth_steps} consecutive steps',
            )
            self._consecutive_growth_steps = 0

        self._previous_velocity_ratio = velocity_ratio

    def _report(self, key, detail):
        message = (
            'Model stability alarm at '
            f'step {self.step_index}, t={self.time_s:.6f} s: '
            f'{detail}. Check dt, coefficient signs, initial state, '
            'and command units.'
        )
        if self.action == 'raise':
            raise ModelStabilityError(message)

        if key not in self._reported_warning_keys:
            warnings.warn(
                message,
                ModelStabilityWarning,
                stacklevel=3,
            )
            self._reported_warning_keys.add(key)


def _vector3(values, name):
    # Finiteness is intentionally checked by observe(), where failures
    # become timestamped ModelStabilityError diagnostics.
    # 有限值由 observe() 专门检查，以便生成带步数和时间的稳定性报警。
    vector = np.asarray(values, dtype=float)
    if vector.shape != (3,):
        raise ValueError(
            f'{name} must have shape (3,), got {vector.shape}'
        )
    return vector


def _limit_vector(values, name):
    if len(values) != 3:
        raise ValueError(f'{name} must contain three values')

    limits = np.array(
        [np.inf if value is None else float(value) for value in values],
        dtype=float,
    )
    if np.any(np.isnan(limits)):
        raise ValueError(f'{name} must not contain NaN')
    if np.any(limits <= 0.0):
        raise ValueError(f'{name} values must be positive or None')
    return limits
