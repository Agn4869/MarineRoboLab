# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for terminal-key twin-thruster mapping."""

from marine_hardware.teleop.keyboard_thrust import KeyboardThrustMapper
import pytest


@pytest.mark.parametrize(
    'key,expected',
    [
        ('w', (3000.0, 3000.0)),
        ('s', (-3000.0, -3000.0)),
        ('a', (-1500.0, 1500.0)),
        ('d', (1500.0, -1500.0)),
        (' ', (0.0, 0.0)),
    ],
)
def test_wasd_maps_to_expected_differential_thrust(key, expected):
    """Each supported movement key should produce the expected pair."""
    command = KeyboardThrustMapper().command_for_key(key)

    assert command is not None
    assert (command.left_n, command.right_n) == expected


def test_q_stops_and_requests_exit():
    """Quit must always carry a neutral command."""
    command = KeyboardThrustMapper().command_for_key('q')

    assert command is not None
    assert command.should_quit
    assert (command.left_n, command.right_n) == (0.0, 0.0)


def test_configuration_is_bounded_by_maximum_thrust():
    """Misconfigured magnitudes should not exceed the safety bound."""
    mapper = KeyboardThrustMapper(
        forward_thrust_n=5000.0,
        turn_thrust_n=4000.0,
        maximum_thrust_n=2000.0,
    )

    assert mapper.command_for_key('w').left_n == 2000.0
    assert mapper.command_for_key('a').right_n == 2000.0
