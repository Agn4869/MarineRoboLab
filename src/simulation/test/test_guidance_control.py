# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for waypoint tracking, LOS, PID, and Otter allocation."""

import math

import numpy as np
import pytest

from simulation.control.otter_allocation import OtterControlAllocator
from simulation.control.pid import PIDController
from simulation.core.angles import shortest_angle_difference_rad
from simulation.dynamics.otter_3dof import Otter3DOF
from simulation.guidance.los import LineOfSightGuidance
from simulation.planning.waypoint_path import (
    Waypoint,
    WaypointPath,
    WaypointTracker,
)


def _example_path():
    return WaypointPath(
        [
            Waypoint(0.0, 0.0),
            Waypoint(100.0, 0.0, desired_speed_m_s=2.0),
            Waypoint(100.0, 100.0, desired_speed_m_s=1.0),
        ]
    )


def test_waypoint_tracker_advances_and_finishes():
    """Arrival circles should advance segments and finish the route."""
    tracker = WaypointTracker(_example_path())

    assert tracker.update(np.array([99.0, 0.0]))
    assert tracker.segment_index == 1
    assert not tracker.finished

    assert tracker.update(np.array([100.0, 99.0]))
    assert tracker.finished


def test_waypoint_tracker_advances_after_crossing_switch_line():
    """Along-track switching should advance a vessel missing the circle."""
    tracker = WaypointTracker(
        _example_path(),
        switch_distance_m=4.0,
    )

    position_before_line = np.array([95.0, 10.0])
    assert not tracker.update(position_before_line)
    assert tracker.segment_index == 0

    position_after_line = np.array([97.0, 10.0])
    assert tracker.distance_to_target(
        position_after_line
    ) > tracker.current_target.acceptance_radius_m
    assert tracker.along_track_distance_to_target(
        position_after_line
    ) == pytest.approx(3.0)

    assert tracker.update(position_after_line)
    assert tracker.segment_index == 1
    assert not tracker.finished


def test_los_steers_back_toward_northbound_path():
    """A vessel east of a northbound path should receive a westward correction."""
    segment = _example_path().segment(0)
    guidance = LineOfSightGuidance(lookahead_distance_m=20.0)

    command = guidance.calculate(np.array([20.0, 10.0]), segment)

    assert command.path_course_rad == pytest.approx(0.0)
    assert command.cross_track_error_m == pytest.approx(10.0)
    assert command.desired_course_rad < 0.0
    assert command.desired_speed_m_s == pytest.approx(2.0)


def test_pid_uses_dt_and_respects_output_limit():
    """PID output should use derivative time and remain saturated safely."""
    controller = PIDController(
        kp=1.0,
        ki=0.5,
        kd=0.2,
        output_limits=(-2.0, 2.0),
        integral_limits=(-1.0, 1.0),
    )

    assert controller.update(1.0, 0.1) == pytest.approx(1.05)
    assert controller.update(10.0, 0.1) == pytest.approx(2.0)
    assert controller.integral == pytest.approx(0.1)


def test_shortest_angle_difference_crosses_pi_boundary():
    """Angular differences should cross pi by the short direction."""
    error = shortest_angle_difference_rad(
        math.radians(-179.0),
        math.radians(179.0),
    )
    assert error == pytest.approx(math.radians(2.0))


def test_otter_allocator_reconstructs_requested_force_and_moment():
    """Allocated propeller thrust should reproduce requested X and N."""
    model = Otter3DOF()
    allocator = OtterControlAllocator(model)
    command = allocator.command_from_force(10.0, 1.0)

    thrust_left, thrust_right = model._propeller_thrust(
        np.array([command.left_rad_s, command.right_rad_s])
    )
    reconstructed_force = thrust_left + thrust_right
    reconstructed_moment = model.thruster_arm * (
        thrust_left - thrust_right
    )

    assert reconstructed_force == pytest.approx(10.0)
    assert reconstructed_moment == pytest.approx(1.0)
