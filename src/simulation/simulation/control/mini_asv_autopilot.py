# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Speed-heading autopilot that outputs an ASV-mini actuator command."""

import math

import numpy as np

from simulation.control.command_levels import SpeedHeadingReference
from simulation.control.pid import PIDController
from simulation.core.angles import shortest_angle_difference_rad
from simulation.control.speed import ProportionalSpeedController
from simulation.dynamics.mini_asv_3dof import MiniASVCommand


class MiniASVSpeedHeadingController:
    """Convert a common motion reference into ASV-mini commands."""

    def __init__(
        self,
        heading_controller=None,
        speed_controller=None,
        bucket_command=0.0,
    ):
        """Create the autopilot from optional inner controllers."""
        self.heading_controller = heading_controller or PIDController(
            kp=1.0,
            kd=1.5,
            output_limits=(
                math.radians(-20.0),
                math.radians(20.0),
            ),
            derivative_filter_n=10.0,
        )
        self.speed_controller = speed_controller or (
            ProportionalSpeedController(
                feedforward_output=4.0,
                kp=4.0,
                output_limits=(0.0, 25.0),
            )
        )
        if not math.isfinite(float(bucket_command)):
            raise ValueError('bucket_command must be finite')
        self.bucket_command = float(bucket_command)

    def reset(self):
        """Reset the stateful heading controller."""
        self.heading_controller.reset()

    def update(
        self,
        reference,
        measured_heading_rad,
        velocity_frd,
        dt,
    ):
        """Return one ASV-mini actuator command."""
        if not isinstance(reference, SpeedHeadingReference):
            raise TypeError('reference must be SpeedHeadingReference')
        velocity = np.asarray(velocity_frd, dtype=float)
        if velocity.shape != (3,):
            raise ValueError(
                'velocity_frd must have shape (3,), '
                f'got {velocity.shape}'
            )

        error = shortest_angle_difference_rad(
            reference.desired_heading_rad,
            measured_heading_rad,
        )
        rudder_angle = self.heading_controller.update(error, dt)
        propeller_speed = self.speed_controller.update(
            reference.desired_speed_m_s,
            velocity[0],
        )
        return MiniASVCommand(
            rudder_angle_rad=rudder_angle,
            propeller_speed_rpm=propeller_speed,
            bucket_command=self.bucket_command,
        )
