# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Simple speed controllers that output a scalar actuator reference."""

import math


class ProportionalSpeedController:
    """Map speed error to a bounded scalar actuator command."""

    def __init__(
        self,
        feedforward_output,
        kp,
        output_limits=(0.0, None),
    ):
        """Configure feedforward, proportional gain and output limits."""
        values = (feedforward_output, kp)
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('speed-controller values must be finite')
        if kp < 0.0:
            raise ValueError('kp must be non-negative')

        self.feedforward_output = float(feedforward_output)
        self.kp = float(kp)
        self.output_min, self.output_max = _output_limits(output_limits)

    def update(self, desired_speed_m_s, measured_speed_m_s):
        """Return one bounded scalar command from speed error."""
        values = (desired_speed_m_s, measured_speed_m_s)
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('speed values must be finite')
        if desired_speed_m_s < 0.0:
            raise ValueError('desired_speed_m_s must be non-negative')

        speed_error = float(desired_speed_m_s) - float(
            measured_speed_m_s
        )
        raw_output = self.feedforward_output + self.kp * speed_error
        return min(max(raw_output, self.output_min), self.output_max)


def _output_limits(values):
    if len(values) != 2:
        raise ValueError('output_limits must contain two values')
    lower = -math.inf if values[0] is None else float(values[0])
    upper = math.inf if values[1] is None else float(values[1])
    if lower >= upper:
        raise ValueError('output limit lower value must be below upper')
    return lower, upper
