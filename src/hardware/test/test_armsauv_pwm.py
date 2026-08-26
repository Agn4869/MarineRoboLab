# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for the deterministic ArmsAUV PWM calibration boundary."""

import math

from marine_hardware.actuators.armsauv_pwm import ArmsAUVPwmMapper


def test_neutral_command_returns_legacy_midpoints():
    """Neutral physical commands should map to legacy neutral PWM values."""
    output = ArmsAUVPwmMapper().map(0.0, 0.0)

    assert output.fin_pwm == (730, 880, 1400, 1220)
    assert output.propeller_pwm == 1385


def test_rudder_command_is_limited_before_pwm_mapping():
    """Commands beyond the mechanical limit should be saturated."""
    mapper = ArmsAUVPwmMapper()

    limited = mapper.map(math.radians(40.0), 0.0)
    boundary = mapper.map(math.radians(33.0), 0.0)

    assert limited == boundary


def test_x_rudder_mixing_changes_both_fin_pairs():
    """X-rudder mixing should combine yaw and pitch commands."""
    mapper = ArmsAUVPwmMapper()

    cruciform = mapper.map(math.radians(10.0), math.radians(5.0))
    x_rudder = mapper.map(
        math.radians(10.0),
        math.radians(5.0),
        x_rudder=True,
    )

    assert x_rudder.fin_pwm != cruciform.fin_pwm
    assert x_rudder.propeller_pwm == cruciform.propeller_pwm
