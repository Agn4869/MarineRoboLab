# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for formation pattern extensions and transition guide points."""

import math

from marine_formation import FormationConfig
from marine_formation import FormationPattern
from marine_formation import FormationReference
from marine_formation import LeaderFollowerFormation
from marine_formation import VesselFormationState
from marine_formation import entry_guides
from marine_formation import exit_guides
from marine_formation import formation_change_guides
import pytest


def vessel(vessel_id, north_m=0.0, east_m=0.0, heading_rad=0.0):
    """Build a one-metre-per-second vessel state."""
    return VesselFormationState(vessel_id, north_m, east_m, heading_rad, 1.0)


def reference(vessel_id, north_m, east_m, heading_rad=0.0, leader=False):
    """Build a formation reference for transition tests."""
    return FormationReference(
        vessel_id=vessel_id,
        is_leader=leader,
        target_north_m=north_m,
        target_east_m=east_m,
        desired_heading_rad=heading_rad,
        desired_speed_m_s=1.0,
        distance_error_m=0.0,
    )


def test_wedge_slots_are_aft_and_outboard():
    formation = LeaderFollowerFormation(FormationConfig(
        pattern=FormationPattern.WEDGE,
        spacing_m=10.0,
        leader_id='leader',
    ))

    refs = formation.references([
        vessel('leader'),
        vessel('alpha'),
        vessel('bravo'),
        vessel('charlie'),
    ])

    assert refs['alpha'].target_north_m == pytest.approx(-10.0)
    assert refs['alpha'].target_east_m == pytest.approx(10.0)
    assert refs['bravo'].target_north_m == pytest.approx(-10.0)
    assert refs['bravo'].target_east_m == pytest.approx(-10.0)
    assert refs['charlie'].target_north_m == pytest.approx(-20.0)
    assert refs['charlie'].target_east_m == pytest.approx(20.0)


def test_formation_change_guides_interpolate_slots():
    current = {'v1': reference('v1', 0.0, 0.0)}
    target = {'v1': reference('v1', 10.0, 20.0)}

    plan = formation_change_guides(current, target, progress=0.25)
    guide = plan.by_vessel()['v1']

    assert plan.mode == 'change'
    assert guide.north_m == pytest.approx(2.5)
    assert guide.east_m == pytest.approx(5.0)


def test_entry_guides_stage_followers_behind_slots():
    target = {
        'leader': reference('leader', 0.0, 0.0, leader=True),
        'follower': reference('follower', 20.0, 0.0, heading_rad=0.0),
    }

    plan = entry_guides([vessel('leader'), vessel('follower', -50.0)], target)
    guide = plan.by_vessel()['follower']

    assert plan.mode == 'entry'
    assert guide.north_m == pytest.approx(10.0)
    assert guide.east_m == pytest.approx(0.0)


def test_exit_guides_fan_vessels_across_exit_heading():
    plan = exit_guides(
        [vessel('a'), vessel('b'), vessel('c')],
        exit_heading_rad=0.0,
        spacing_m=8.0,
    )
    guides = plan.by_vessel()

    assert plan.mode == 'exit'
    assert guides['a'].east_m == pytest.approx(0.0)
    assert guides['b'].east_m == pytest.approx(8.0)
    assert guides['c'].east_m == pytest.approx(-8.0)