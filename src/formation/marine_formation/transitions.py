# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Formation transition, entry and exit guide-point helpers."""

from dataclasses import dataclass
import math

from marine_formation.leader_follower import FormationReference
from marine_formation.leader_follower import VesselFormationState


@dataclass(frozen=True)
class FormationGuidePoint:
    """Store one intermediate point for a vessel during a formation change."""

    vessel_id: str
    north_m: float
    east_m: float
    stage: str

    def __post_init__(self):
        """Validate guide-point values."""
        vessel_id = str(self.vessel_id).strip()
        stage = str(self.stage).strip()
        if not vessel_id:
            raise ValueError('vessel_id must not be empty')
        if not stage:
            raise ValueError('stage must not be empty')
        if not math.isfinite(self.north_m) or not math.isfinite(self.east_m):
            raise ValueError('guide-point coordinates must be finite')
        object.__setattr__(self, 'vessel_id', vessel_id)
        object.__setattr__(self, 'stage', stage)


@dataclass(frozen=True)
class FormationTransitionPlan:
    """Store guide points grouped under one transition mode."""

    mode: str
    guide_points: tuple[FormationGuidePoint, ...]

    def by_vessel(self):
        """Return guide points keyed by vessel id."""
        return {point.vessel_id: point for point in self.guide_points}


def formation_change_guides(current, target, progress):
    """Interpolate current slots toward target slots for smooth changes."""
    progress = _clamp01(progress)
    guide_points = []
    for vessel_id, target_ref in sorted(target.items()):
        current_ref = current.get(vessel_id, target_ref)
        north = _lerp(
            current_ref.target_north_m,
            target_ref.target_north_m,
            progress,
        )
        east = _lerp(
            current_ref.target_east_m,
            target_ref.target_east_m,
            progress,
        )
        guide_points.append(FormationGuidePoint(
            vessel_id=vessel_id,
            north_m=north,
            east_m=east,
            stage='change',
        ))
    return FormationTransitionPlan('change', tuple(guide_points))


def entry_guides(states, target, staging_distance_m=10.0):
    """Place each joining follower behind its final slot before capture."""
    if staging_distance_m < 0.0:
        raise ValueError('staging_distance_m must be non-negative')
    state_by_id = {state.vessel_id: state for state in states}
    guide_points = []
    for vessel_id, reference in sorted(target.items()):
        if reference.is_leader:
            guide_points.append(FormationGuidePoint(
                vessel_id,
                reference.target_north_m,
                reference.target_east_m,
                'leader_hold',
            ))
            continue
        state = state_by_id.get(vessel_id)
        heading = reference.desired_heading_rad
        north = reference.target_north_m - staging_distance_m * math.cos(heading)
        east = reference.target_east_m - staging_distance_m * math.sin(heading)
        if state is not None and _distance_to_ref(state, reference) <= staging_distance_m:
            north = reference.target_north_m
            east = reference.target_east_m
        guide_points.append(FormationGuidePoint(vessel_id, north, east, 'entry'))
    return FormationTransitionPlan('entry', tuple(guide_points))


def exit_guides(states, exit_heading_rad, spacing_m=10.0):
    """Fan vessels out along a line normal to the exit heading."""
    if spacing_m <= 0.0:
        raise ValueError('spacing_m must be positive')
    port_north = -math.sin(exit_heading_rad)
    port_east = math.cos(exit_heading_rad)
    guide_points = []
    for index, state in enumerate(sorted(states, key=lambda item: item.vessel_id)):
        side_index = (index + 1) // 2
        side_sign = 0.0 if index == 0 else (1.0 if index % 2 else -1.0)
        offset = side_sign * side_index * spacing_m
        guide_points.append(FormationGuidePoint(
            state.vessel_id,
            state.north_m + offset * port_north,
            state.east_m + offset * port_east,
            'exit',
        ))
    return FormationTransitionPlan('exit', tuple(guide_points))


def _distance_to_ref(state, reference):
    return math.hypot(
        state.north_m - reference.target_north_m,
        state.east_m - reference.target_east_m,
    )


def _lerp(first, second, progress):
    return first + progress * (second - first)


def _clamp01(value):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError('progress must be finite')
    return min(1.0, max(0.0, value))