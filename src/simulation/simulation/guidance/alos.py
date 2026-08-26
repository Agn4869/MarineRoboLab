# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Adaptive line-of-sight guidance with sideslip estimation."""

from dataclasses import dataclass
import math

from simulation.core.angles import wrap_to_pi
from simulation.guidance.los import LineOfSightGuidance
from simulation.planning.waypoint_path import PathSegment


@dataclass(frozen=True)
class ALOSCommand:
    """Expose ALOS geometry, motion references and sideslip estimate."""

    desired_course_rad: float
    desired_speed_m_s: float
    path_course_rad: float
    cross_track_error_m: float
    estimated_sideslip_rad: float


class AdaptiveLineOfSightGuidance:
    """Generate desired NED course while estimating constant sideslip."""

    def __init__(
        self,
        lookahead_distance_m,
        adaptive_gain=0.04,
        sideslip_limit_rad=math.radians(45.0),
        adaptive_gate_m=None,
    ):
        """Configure ALOS geometry and adaptation limits."""
        if not math.isfinite(float(adaptive_gain)):
            raise ValueError('adaptive_gain must be finite')
        if adaptive_gain < 0.0:
            raise ValueError('adaptive_gain must be non-negative')
        if not math.isfinite(float(sideslip_limit_rad)):
            raise ValueError('sideslip_limit_rad must be finite')
        if sideslip_limit_rad <= 0.0:
            raise ValueError('sideslip_limit_rad must be positive')
        if adaptive_gate_m is not None:
            if not math.isfinite(float(adaptive_gate_m)):
                raise ValueError('adaptive_gate_m must be finite')
            if adaptive_gate_m < 0.0:
                raise ValueError('adaptive_gate_m must be non-negative')

        self._los = LineOfSightGuidance(lookahead_distance_m)
        self.lookahead_distance_m = self._los.lookahead_distance_m
        self.adaptive_gain = float(adaptive_gain)
        self.sideslip_limit_rad = float(sideslip_limit_rad)
        self.adaptive_gate_m = (
            None
            if adaptive_gate_m is None
            else float(adaptive_gate_m)
        )
        self.reset()

    @property
    def estimated_sideslip_rad(self):
        """Return the current adaptive sideslip estimate."""
        return self._estimated_sideslip_rad

    def reset(self):
        """Clear the adaptive sideslip estimate."""
        self._estimated_sideslip_rad = 0.0

    def calculate(self, position_ne, segment, dt):
        """Calculate one ALOS command for a local NED path segment."""
        if not isinstance(segment, PathSegment):
            raise TypeError('segment must be a PathSegment')
        if not math.isfinite(float(dt)) or dt <= 0.0:
            raise ValueError('dt must be finite and positive')

        los_command = self._los.calculate(position_ne, segment)

        # The reference Simulink ye sign is opposite to the existing LOS
        # cross-track convention. Convert it only inside this adapter.
        simulink_cross_track = -los_command.cross_track_error_m
        correction_input = (
            simulink_cross_track
            + self.lookahead_distance_m
            * self._estimated_sideslip_rad
        )

        active_gain = self.adaptive_gain
        if (
            self.adaptive_gate_m is not None
            and abs(simulink_cross_track) > self.adaptive_gate_m
        ):
            active_gain = 0.0

        estimate_rate = (
            1.45
            * simulink_cross_track
            * self.lookahead_distance_m
            * active_gain
            / math.sqrt(
                self.lookahead_distance_m**2
                + correction_input**2
            )
        )
        next_estimate = (
            self._estimated_sideslip_rad
            + float(dt) * estimate_rate
        )
        self._estimated_sideslip_rad = min(
            max(next_estimate, -self.sideslip_limit_rad),
            self.sideslip_limit_rad,
        )

        desired_course = wrap_to_pi(
            los_command.path_course_rad
            + math.atan2(
                correction_input,
                self.lookahead_distance_m,
            )
        )

        return ALOSCommand(
            desired_course_rad=desired_course,
            desired_speed_m_s=los_command.desired_speed_m_s,
            path_course_rad=los_command.path_course_rad,
            cross_track_error_m=los_command.cross_track_error_m,
            estimated_sideslip_rad=self._estimated_sideslip_rad,
        )
