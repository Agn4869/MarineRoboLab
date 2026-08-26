# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Standard line-of-sight guidance for local NED waypoint segments."""

from dataclasses import dataclass
import math

import numpy as np

from simulation.core.angles import wrap_to_pi
from simulation.planning.waypoint_path import PathSegment


@dataclass(frozen=True)
class LOSCommand:
    """Expose LOS geometry and the resulting motion references."""

    desired_course_rad: float
    desired_speed_m_s: float
    path_course_rad: float
    cross_track_error_m: float


class LineOfSightGuidance:
    """Generate desired NED course from one active path segment."""

    def __init__(self, lookahead_distance_m):
        """Set the positive LOS lookahead distance."""
        if not math.isfinite(float(lookahead_distance_m)):
            raise ValueError('lookahead_distance_m must be finite')
        if lookahead_distance_m <= 0.0:
            raise ValueError('lookahead_distance_m must be positive')
        self.lookahead_distance_m = float(lookahead_distance_m)

    def calculate(self, position_ne, segment):
        """Calculate cross-track error and desired NED course."""
        if not isinstance(segment, PathSegment):
            raise TypeError('segment must be a PathSegment')

        position = np.asarray(position_ne, dtype=float)
        if position.shape != (2,):
            raise ValueError(
                'position_ne must have shape (2,), '
                f'got {position.shape}'
            )

        start = segment.start.position_ne
        displacement = segment.end.position_ne - start
        path_course = math.atan2(displacement[1], displacement[0])
        relative_position = position - start

        cross_track_error = (
            -math.sin(path_course) * relative_position[0]
            + math.cos(path_course) * relative_position[1]
        )
        correction = math.atan2(
            cross_track_error,
            self.lookahead_distance_m,
        )
        desired_course = wrap_to_pi(path_course - correction)

        return LOSCommand(
            desired_course_rad=desired_course,
            desired_speed_m_s=segment.end.desired_speed_m_s,
            path_course_rad=path_course,
            cross_track_error_m=cross_track_error,
        )
