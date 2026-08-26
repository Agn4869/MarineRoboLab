# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for fixed leader-follower formation references."""

import math

from marine_formation import FormationConfig
from marine_formation import FormationPattern
from marine_formation import LeaderFollowerFormation
from marine_formation import LeaderMotionReference
from marine_formation import VesselFormationState
import pytest


def vessel(vessel_id, north_m=0.0, east_m=0.0, heading_rad=0.0):
    """Build a one-metre-per-second vessel state."""
    return VesselFormationState(
        vessel_id=vessel_id,
        north_m=north_m,
        east_m=east_m,
        heading_rad=heading_rad,
        speed_m_s=1.0,
    )


def test_explicit_leader_anchors_line_abreast_slots():
    formation = LeaderFollowerFormation(FormationConfig(
        pattern=FormationPattern.LINE_ABREAST,
        spacing_m=10.0,
        leader_id='leader',
    ))

    references = formation.references([
        vessel('leader'),
        vessel('alpha'),
        vessel('bravo'),
    ])

    assert references['leader'].is_leader
    assert references['alpha'].target_north_m == pytest.approx(0.0)
    assert references['alpha'].target_east_m == pytest.approx(10.0)
    assert references['bravo'].target_north_m == pytest.approx(0.0)
    assert references['bravo'].target_east_m == pytest.approx(-10.0)


def test_column_slots_follow_leader_heading():
    formation = LeaderFollowerFormation(FormationConfig(
        pattern=FormationPattern.COLUMN,
        spacing_m=8.0,
        leader_id='leader',
    ))

    references = formation.references([
        vessel('leader', 100.0, 50.0, math.pi * 0.5),
        vessel('alpha'),
        vessel('bravo'),
    ])

    assert references['alpha'].target_north_m == pytest.approx(100.0)
    assert references['alpha'].target_east_m == pytest.approx(42.0)
    assert references['bravo'].target_east_m == pytest.approx(34.0)


def test_leader_defaults_to_lowest_vessel_id():
    formation = LeaderFollowerFormation(FormationConfig(
        pattern=FormationPattern.COLUMN,
        spacing_m=5.0,
    ))

    references = formation.references([vessel('vessel_2'), vessel('vessel_1')])

    assert references['vessel_1'].is_leader


def test_follower_speed_increases_when_behind_column_slot():
    formation = LeaderFollowerFormation(FormationConfig(
        pattern=FormationPattern.COLUMN,
        spacing_m=10.0,
        leader_id='leader',
        position_gain_s=0.5,
        maximum_speed_m_s=3.0,
    ))

    references = formation.references([
        vessel('leader', north_m=100.0),
        vessel('follower', north_m=70.0),
    ])

    follower = references['follower']
    assert follower.target_north_m == pytest.approx(90.0)
    assert follower.desired_speed_m_s == pytest.approx(3.0)
    assert follower.desired_heading_rad == pytest.approx(0.0)


def test_line_abreast_cross_track_error_adds_correction_velocity():
    formation = LeaderFollowerFormation(FormationConfig(
        pattern=FormationPattern.LINE_ABREAST,
        spacing_m=10.0,
        leader_id='leader',
        position_gain_s=0.1,
    ))

    references = formation.references([
        vessel('leader'),
        vessel('follower'),
    ])

    follower = references['follower']
    assert follower.desired_speed_m_s == pytest.approx(math.sqrt(2.0))
    assert follower.desired_heading_rad == pytest.approx(math.pi * 0.25)


def test_leader_motion_command_passes_through_without_rotating_slots():
    formation = LeaderFollowerFormation(FormationConfig(
        pattern=FormationPattern.LINE_ABREAST,
        spacing_m=10.0,
        leader_id='leader',
        position_gain_s=0.1,
        maximum_speed_m_s=5.0,
    ))

    references = formation.references(
        [vessel('leader'), vessel('follower')],
        leader_motion=LeaderMotionReference(
            desired_heading_rad=math.pi * 0.5,
            desired_speed_m_s=2.0,
        ),
    )

    assert references['leader'].desired_heading_rad == pytest.approx(
        math.pi * 0.5
    )
    assert references['leader'].desired_speed_m_s == pytest.approx(2.0)
    assert references['follower'].target_north_m == pytest.approx(0.0)
    assert references['follower'].target_east_m == pytest.approx(10.0)
    assert references['follower'].desired_heading_rad == pytest.approx(
        math.atan2(1.0, 2.0)
    )
    assert references['follower'].desired_speed_m_s == pytest.approx(
        math.sqrt(5.0)
    )


def test_missing_configured_leader_is_rejected():
    formation = LeaderFollowerFormation(FormationConfig(
        pattern=FormationPattern.COLUMN,
        spacing_m=10.0,
        leader_id='missing',
    ))

    with pytest.raises(ValueError, match='configured leader is absent'):
        formation.references([vessel('vessel_1')])
