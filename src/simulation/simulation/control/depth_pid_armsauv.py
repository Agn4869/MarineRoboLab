# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Direct depth PID for the longitudinal ArmsAUV reference model."""

import math

from simulation.control.command_levels import DepthReference
from simulation.control.pid import PIDController
from simulation.dynamics.armsauv_longitudinal import (
    ArmsAUVCommand,
    ArmsAUVLongitudinalState,
)
from simulation.sensors.armsauv import ArmsAUVSensorSample


class DepthPIDControllerArmsAUV:
    """Map positive-down depth error to a bounded stern-plane command."""

    def __init__(
        self,
        kp=0.12,
        ki=0.0,
        kd=0.08,
        stern_limit_rad=math.radians(20.0),
        propeller_force_n=2.4,
        derivative_filter_n=5.0,
    ):
        """Configure PID gains and the fixed propulsion command."""
        stern_limit_rad = float(stern_limit_rad)
        propeller_force_n = float(propeller_force_n)
        if not math.isfinite(stern_limit_rad) or stern_limit_rad <= 0.0:
            raise ValueError('stern_limit_rad must be finite and positive')
        if not math.isfinite(propeller_force_n):
            raise ValueError('propeller_force_n must be finite')

        self.stern_limit_rad = stern_limit_rad
        self.propeller_force_n = propeller_force_n
        self._pid = PIDController(
            kp=kp,
            ki=ki,
            kd=kd,
            output_limits=(-stern_limit_rad, stern_limit_rad),
            integral_limits=(-stern_limit_rad, stern_limit_rad),
            derivative_filter_n=derivative_filter_n,
        )

    def reset(self):
        """Clear PID history before a new episode or mission."""
        self._pid.reset()

    def update(self, reference, measurement, dt):
        """Return a command from a sensor sample or legacy truth state."""
        if not isinstance(reference, DepthReference):
            raise TypeError('reference must be a DepthReference')
        if isinstance(measurement, ArmsAUVSensorSample):
            measured_depth_m = measurement.depth_m
        elif isinstance(measurement, ArmsAUVLongitudinalState):
            # Kept for existing offline callers. New comparisons and ROS
            # wrappers should pass ArmsAUVSensorSample instead of truth state.
            measured_depth_m = measurement.depth_m
        else:
            raise TypeError(
                'measurement must be an ArmsAUVSensorSample or '
                'ArmsAUVLongitudinalState'
            )

        return self._command_from_depth(reference, measured_depth_m, dt)

    def update_observation(self, reference, observation, dt):
        """Return a command using the same sensor boundary as ADRC."""
        if not isinstance(reference, DepthReference):
            raise TypeError('reference must be a DepthReference')
        if not isinstance(observation, ArmsAUVSensorSample):
            raise TypeError('observation must be an ArmsAUVSensorSample')

        return self.update(reference, observation, dt)

    def _command_from_depth(self, reference, measured_depth_m, dt):
        # Positive depth error requests a positive stern-plane angle, which
        # produces a nose-down pitch in the ArmsAUV sign convention.
        depth_error = reference.desired_depth_m - measured_depth_m
        stern_angle = self._pid.update(depth_error, dt)
        return ArmsAUVCommand(
            propeller_force_n=self.propeller_force_n,
            stern_angle_rad=stern_angle,
        )
