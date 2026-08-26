# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Relative-water velocity, ground velocity, course and sideslip."""

from dataclasses import dataclass
import math

import numpy as np

from simulation.core.angles import (
    shortest_angle_difference_rad,
    wrap_to_pi,
)
from simulation.environment.current import ConstantCurrentNED


@dataclass(frozen=True)
class RelativeMotion2D:
    """Expose horizontal ground motion and direction angles."""

    ground_velocity_ned: np.ndarray
    course_rad: float
    sideslip_rad: float


def body_velocity_to_ned(velocity_frd, heading_rad):
    """Transform [u, v, r] FRD velocity into horizontal NED velocity."""
    velocity = np.asarray(velocity_frd, dtype=float)
    if velocity.shape != (3,):
        raise ValueError(
            'velocity_frd must have shape (3,), '
            f'got {velocity.shape}'
        )
    if not math.isfinite(float(heading_rad)):
        raise ValueError('heading_rad must be finite')

    surge, sway, _ = velocity
    cosine = math.cos(heading_rad)
    sine = math.sin(heading_rad)
    north = cosine * surge - sine * sway
    east = sine * surge + cosine * sway
    return np.array([north, east])


def calculate_relative_motion(
    velocity_frd,
    heading_rad,
    current=None,
):
    """Calculate ground velocity, NED course and sideslip angle."""
    water_relative_ned = body_velocity_to_ned(
        velocity_frd,
        heading_rad,
    )
    active_current = current or ConstantCurrentNED()
    if not isinstance(active_current, ConstantCurrentNED):
        raise TypeError('current must be ConstantCurrentNED')

    ground_velocity = (
        water_relative_ned
        + active_current.velocity_ned()[:2]
    )
    speed = float(np.linalg.norm(ground_velocity))
    if speed <= 1e-12:
        course = wrap_to_pi(heading_rad)
    else:
        course = wrap_to_pi(
            math.atan2(ground_velocity[1], ground_velocity[0])
        )
    sideslip = shortest_angle_difference_rad(course, heading_rad)
    return RelativeMotion2D(
        ground_velocity_ned=ground_velocity,
        course_rad=course,
        sideslip_rad=sideslip,
    )
