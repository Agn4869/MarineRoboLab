# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Reusable fixed-step PID control with explicit limits and time step."""

import math


class PIDController:
    """Calculate one scalar PID output for a fixed or variable time step."""
    ### 把航向误差转换成舵角命令

    def __init__(
        self,
        kp,
        ki=0.0,
        kd=0.0,
        output_limits=(None, None),
        integral_limits=(None, None),
        derivative_filter_n=None,
    ):
        """Configure PID gains and optional output/integral limits."""
        gains = (kp, ki, kd)
        if not all(math.isfinite(float(gain)) for gain in gains):
            raise ValueError('PID gains must be finite')
        if any(float(gain) < 0.0 for gain in gains):
            raise ValueError('PID gains must be non-negative')
        if derivative_filter_n is not None:
            if not math.isfinite(float(derivative_filter_n)):
                raise ValueError('derivative_filter_n must be finite')
            if derivative_filter_n <= 0.0:
                raise ValueError('derivative_filter_n must be positive')

        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.derivative_filter_n = (
            None
            if derivative_filter_n is None
            else float(derivative_filter_n)
        )
        self.output_min, self.output_max = _limits(
            output_limits,
            'output_limits',
        )
        self.integral_min, self.integral_max = _limits(
            integral_limits,
            'integral_limits',
        )
        self.reset()

    @property
    def integral(self):
        """Return the accumulated integral state."""
        return self._integral

    def reset(self):
        """Clear integral and derivative history."""
        self._integral = 0.0
        self._previous_error = None
        self._filtered_derivative = 0.0

    def update(self, error, dt):
        """Advance the controller by one positive time step."""
        error = float(error)
        dt = float(dt)
        if not math.isfinite(error):
            raise ValueError('error must be finite')
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError('dt must be finite and positive')

        previous_integral = self._integral
        candidate_integral = _clamp(
            previous_integral + error * dt,
            self.integral_min,
            self.integral_max,
        )
        if self._previous_error is None:
            raw_derivative = 0.0
        else:
            raw_derivative = (error - self._previous_error) / dt

        if self.derivative_filter_n is None:
            derivative = raw_derivative
        else:
            self._filtered_derivative += (
                dt
                * self.derivative_filter_n
                * (raw_derivative - self._filtered_derivative)
            )
            derivative = self._filtered_derivative

        raw_output = (
            self.kp * error
            + self.ki * candidate_integral
            + self.kd * derivative
        )
        output = _clamp(
            raw_output,
            self.output_min,
            self.output_max,
        )

        drives_upper_saturation = (
            raw_output > self.output_max and error > 0.0
        )
        drives_lower_saturation = (
            raw_output < self.output_min and error < 0.0
        )
        if drives_upper_saturation or drives_lower_saturation:
            self._integral = previous_integral
            raw_output = (
                self.kp * error
                + self.ki * self._integral
                + self.kd * derivative
            )
            output = _clamp(
                raw_output,
                self.output_min,
                self.output_max,
            )
        else:
            self._integral = candidate_integral

        self._previous_error = error
        return output


def _limits(values, name):
    if len(values) != 2:
        raise ValueError(f'{name} must contain two values')
    lower = -math.inf if values[0] is None else float(values[0])
    upper = math.inf if values[1] is None else float(values[1])
    if lower >= upper:
        raise ValueError(f'{name} lower value must be below upper value')
    return lower, upper


def _clamp(value, lower, upper):
    return min(max(float(value), lower), upper)
