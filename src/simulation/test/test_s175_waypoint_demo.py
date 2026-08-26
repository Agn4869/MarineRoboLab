# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for the ROS-independent S175 waypoint demo closed loop."""

import math

import pytest

from simulation.communication.mqtt_legacy_protocol import Control0361
from simulation.nodes.s175_waypoint_demo_node import (
    s175_command_from_0361,
)
from simulation.nodes.s175_waypoint_demo_node import (
    S175WaypointClosedLoop,
)


def test_single_enu_waypoint_is_reached():
    """A single browser waypoint should complete the closed loop."""
    loop = S175WaypointClosedLoop(dt=0.02)
    loop.set_path_enu([(30.0, 40.0)])

    for _ in range(6000):
        loop.step()
        if loop.completed:
            break

    north_m, east_m = loop.state.pose_ned[:2]
    assert loop.completed
    assert math.hypot(30.0 - east_m, 40.0 - north_m) <= 3.1
    assert not loop.active


def test_path_must_leave_current_position():
    """A zero-length route should be rejected clearly."""
    loop = S175WaypointClosedLoop()

    try:
        loop.set_path_enu([(0.0, 0.0)])
    except ValueError as error:
        assert 'away from the vessel' in str(error)
    else:
        raise AssertionError('zero-length path must be rejected')


def test_0361_percent_command_maps_to_s175_fixed_workpoint():
    command = s175_command_from_0361(
        Control0361(20.0, 20.0, 40.0, 40.0, 0.0, 0.0),
        pwm_us=1400.0,
        rudder_limit_deg=25.0,
    )

    assert command.pwm_us == pytest.approx(1400.0)
    assert math.degrees(command.rudder_angle_rad) == pytest.approx(10.0)


def test_zero_throttle_0361_maps_to_stop():
    command = s175_command_from_0361(
        Control0361(0.0, 0.0, 100.0, 100.0, 0.0, 0.0)
    )

    assert command is None
