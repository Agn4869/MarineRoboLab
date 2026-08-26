# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for scalar angular normalization and differences."""

import math

import pytest

from simulation.core.angles import (
    shortest_angle_difference_rad,
    wrap_to_pi,
)


def test_wrap_to_pi_removes_complete_revolutions():
    """Adding a complete revolution should not change an angle."""
    original_angle = 0.3
    wrapped_angle = wrap_to_pi(original_angle + 2.0 * math.pi)
    assert wrapped_angle == pytest.approx(original_angle)


@pytest.mark.parametrize(
    "target_deg, current_deg, expected_deg",
    [
        (-179.0, 179.0, 2.0),
        (179.0, -179.0, -2.0),
        (10.0, 350.0, 20.0),
        (350.0, 10.0, -20.0),
    ],
)
def test_shortest_angle_difference_uses_signed_shortest_rotation(
    target_deg,
    current_deg,
    expected_deg,
):
    """The target-current convention should survive angle wrapping."""
    difference = shortest_angle_difference_rad(
        math.radians(target_deg),
        math.radians(current_deg),
    )
    assert difference == pytest.approx(math.radians(expected_deg))
