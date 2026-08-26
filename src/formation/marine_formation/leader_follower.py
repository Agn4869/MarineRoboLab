# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Small, deterministic leader-follower formation controller."""

from dataclasses import dataclass
from enum import Enum
import math


class FormationPattern(str, Enum):
    """Formation geometries supported by the first implementation."""

    LINE_ABREAST = 'line_abreast'
    COLUMN = 'column'
    WEDGE = 'wedge'


@dataclass(frozen=True)
class VesselFormationState:
    """Minimal NED state consumed by the formation algorithm."""

    vessel_id: str
    north_m: float
    east_m: float
    heading_rad: float
    speed_m_s: float

    def __post_init__(self) -> None:
        """Validate the state boundary."""
        vessel_id = str(self.vessel_id).strip()
        if not vessel_id:
            raise ValueError('vessel_id must not be empty')
        values = (
            self.north_m,
            self.east_m,
            self.heading_rad,
            self.speed_m_s,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('vessel state values must be finite')
        if self.speed_m_s < 0.0:
            raise ValueError('speed_m_s must be non-negative')
        object.__setattr__(self, 'vessel_id', vessel_id)


@dataclass(frozen=True)
class FormationConfig:
    """Configure a fixed leader-follower formation."""

    pattern: FormationPattern
    spacing_m: float
    leader_id: str | None = None
    position_gain_s: float = 0.25
    maximum_speed_m_s: float = 3.0
    arrival_radius_m: float = 0.5

    def __post_init__(self) -> None:
        """Validate formation geometry and reference limits."""
        object.__setattr__(self, 'pattern', FormationPattern(self.pattern))
        if self.leader_id is not None:
            leader_id = str(self.leader_id).strip()
            if not leader_id:
                raise ValueError('leader_id must not be empty when provided')
            object.__setattr__(self, 'leader_id', leader_id)
        values = (
            self.spacing_m,
            self.position_gain_s,
            self.maximum_speed_m_s,
            self.arrival_radius_m,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('formation configuration values must be finite')
        if self.spacing_m <= 0.0:
            raise ValueError('spacing_m must be positive')
        if self.position_gain_s < 0.0:
            raise ValueError('position_gain_s must be non-negative')
        if self.maximum_speed_m_s <= 0.0:
            raise ValueError('maximum_speed_m_s must be positive')
        if self.arrival_radius_m < 0.0:
            raise ValueError('arrival_radius_m must be non-negative')


@dataclass(frozen=True)
class LeaderMotionReference:
    """Generic heading-speed command supplied by the leader's task."""

    desired_heading_rad: float
    desired_speed_m_s: float

    def __post_init__(self) -> None:
        """Validate the task-to-formation boundary."""
        values = (self.desired_heading_rad, self.desired_speed_m_s)
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('leader motion reference values must be finite')
        if self.desired_speed_m_s < 0.0:
            raise ValueError('desired_speed_m_s must be non-negative')


@dataclass(frozen=True)
class FormationReference:
    """Target slot and speed-heading reference for one vessel."""

    vessel_id: str
    is_leader: bool
    target_north_m: float
    target_east_m: float
    desired_heading_rad: float
    desired_speed_m_s: float
    distance_error_m: float


class LeaderFollowerFormation:
    """Generate fixed line-abreast or column references from one leader."""

    def __init__(self, config: FormationConfig) -> None:
        self.config = config

    def references(
        self,
        states: list[VesselFormationState],
        *,
        leader_motion: LeaderMotionReference | None = None,
    ) -> dict[str, FormationReference]:
        """Return references, optionally passing through a leader command."""
        state_by_id = self._states_by_id(states)
        leader = self._select_leader(state_by_id)
        leader_heading = (
            leader.heading_rad
            if leader_motion is None
            else leader_motion.desired_heading_rad
        )
        leader_speed = (
            leader.speed_m_s
            if leader_motion is None
            else leader_motion.desired_speed_m_s
        )
        follower_ids = sorted(
            vessel_id
            for vessel_id in state_by_id
            if vessel_id != leader.vessel_id
        )
        slots = self._slots(leader, follower_ids)
        references = {
            leader.vessel_id: FormationReference(
                vessel_id=leader.vessel_id,
                is_leader=True,
                target_north_m=leader.north_m,
                target_east_m=leader.east_m,
                desired_heading_rad=_wrap_to_pi(leader_heading),
                desired_speed_m_s=min(
                    leader_speed,
                    self.config.maximum_speed_m_s,
                ),
                distance_error_m=0.0,
            )
        }
        for vessel_id in follower_ids:
            references[vessel_id] = self._follower_reference(
                state_by_id[vessel_id],
                leader,
                slots[vessel_id],
                leader_heading=leader_heading,
                leader_speed=leader_speed,
            )
        return references

    @staticmethod
    def _states_by_id(
        states: list[VesselFormationState],
    ) -> dict[str, VesselFormationState]:
        if not states:
            raise ValueError('formation requires at least one vessel state')
        state_by_id = {state.vessel_id: state for state in states}
        if len(state_by_id) != len(states):
            raise ValueError('vessel_id values must be unique')
        return state_by_id

    def _select_leader(
        self,
        state_by_id: dict[str, VesselFormationState],
    ) -> VesselFormationState:
        if self.config.leader_id is None:
            return state_by_id[sorted(state_by_id)[0]]
        try:
            return state_by_id[self.config.leader_id]
        except KeyError as error:
            raise ValueError(
                f'configured leader is absent: {self.config.leader_id}'
            ) from error

    def _slots(
        self,
        leader: VesselFormationState,
        follower_ids: list[str],
    ) -> dict[str, tuple[float, float]]:
        forward_north = math.cos(leader.heading_rad)
        forward_east = math.sin(leader.heading_rad)
        starboard_north = -forward_east
        starboard_east = forward_north
        slots = {}
        for index, vessel_id in enumerate(follower_ids, start=1):
            if self.config.pattern is FormationPattern.COLUMN:
                multiplier = -index * self.config.spacing_m
                north = leader.north_m + multiplier * forward_north
                east = leader.east_m + multiplier * forward_east
            elif self.config.pattern is FormationPattern.WEDGE:
                side_index = (index + 1) // 2
                side_sign = 1.0 if index % 2 else -1.0
                aft = -side_index * self.config.spacing_m
                lateral = side_sign * side_index * self.config.spacing_m
                north = (
                    leader.north_m
                    + aft * forward_north
                    + lateral * starboard_north
                )
                east = (
                    leader.east_m
                    + aft * forward_east
                    + lateral * starboard_east
                )
            else:
                side_index = (index + 1) // 2
                side_sign = 1.0 if index % 2 else -1.0
                multiplier = side_sign * side_index * self.config.spacing_m
                north = leader.north_m + multiplier * starboard_north
                east = leader.east_m + multiplier * starboard_east
            slots[vessel_id] = (north, east)
        return slots

    def _follower_reference(
        self,
        follower: VesselFormationState,
        leader: VesselFormationState,
        slot: tuple[float, float],
        *,
        leader_heading: float,
        leader_speed: float,
    ) -> FormationReference:
        error_north = slot[0] - follower.north_m
        error_east = slot[1] - follower.east_m
        distance_error = math.hypot(error_north, error_east)
        forward_north = math.cos(leader.heading_rad)
        forward_east = math.sin(leader.heading_rad)
        if distance_error <= self.config.arrival_radius_m:
            desired_heading = leader_heading
            desired_speed = leader_speed
        else:
            desired_velocity_north = (
                leader_speed * forward_north
                + self.config.position_gain_s * error_north
            )
            desired_velocity_east = (
                leader_speed * forward_east
                + self.config.position_gain_s * error_east
            )
            desired_speed = math.hypot(
                desired_velocity_north,
                desired_velocity_east,
            )
            if desired_speed <= 1e-12:
                desired_heading = leader_heading
            else:
                desired_heading = math.atan2(
                    desired_velocity_east,
                    desired_velocity_north,
                )
        desired_speed = min(
            self.config.maximum_speed_m_s,
            desired_speed,
        )
        return FormationReference(
            vessel_id=follower.vessel_id,
            is_leader=False,
            target_north_m=slot[0],
            target_east_m=slot[1],
            desired_heading_rad=_wrap_to_pi(desired_heading),
            desired_speed_m_s=desired_speed,
            distance_error_m=distance_error,
        )


def _wrap_to_pi(angle_rad: float) -> float:
    """Wrap radians to [-pi, pi)."""
    return (float(angle_rad) + math.pi) % (2.0 * math.pi) - math.pi
