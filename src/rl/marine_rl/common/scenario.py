# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Depth scenario, safety and terminal-state definitions."""

from dataclasses import dataclass
import math

from simulation.dynamics.armsauv_longitudinal import (
    ArmsAUVLongitudinalModel,
    ArmsAUVLongitudinalState,
)


@dataclass(frozen=True)
class DepthScenario:
    """Configure one depth episode without algorithm hyperparameters."""

    target_depth_m: float = 3.0
    dt: float = 0.05
    max_steps: int = 320
    propeller_force_n: float = 2.4
    stern_limit_rad: float = math.radians(20.0)
    maximum_depth_m: float = 20.0
    maximum_pitch_rad: float = math.radians(60.0)
    success_depth_tolerance_m: float = 0.2
    success_depth_rate_m_s: float = 0.05
    success_pitch_rad: float = math.radians(10.0)
    success_hold_steps: int = 5
    success_bonus: float = 5.0

    def __post_init__(self):
        """Validate task limits and positive timing values."""
        finite_values = (
            self.target_depth_m,
            self.dt,
            self.propeller_force_n,
            self.stern_limit_rad,
            self.maximum_depth_m,
            self.maximum_pitch_rad,
            self.success_depth_tolerance_m,
            self.success_depth_rate_m_s,
            self.success_pitch_rad,
            self.success_bonus,
        )
        if not all(
            math.isfinite(float(value))
            for value in finite_values
        ):
            raise ValueError('depth scenario values must be finite')
        if self.target_depth_m < 0.0:
            raise ValueError('target_depth_m must be non-negative')
        if self.dt <= 0.0:
            raise ValueError('dt must be positive')
        if not isinstance(self.max_steps, int) or self.max_steps <= 0:
            raise ValueError('max_steps must be a positive integer')
        if self.stern_limit_rad <= 0.0:
            raise ValueError('stern_limit_rad must be positive')
        if self.maximum_depth_m <= 0.0:
            raise ValueError('maximum_depth_m must be positive')
        if self.target_depth_m > self.maximum_depth_m:
            raise ValueError('target depth exceeds maximum_depth_m')
        if self.maximum_pitch_rad <= 0.0:
            raise ValueError('maximum_pitch_rad must be positive')
        if self.success_depth_tolerance_m <= 0.0:
            raise ValueError('success depth tolerance must be positive')
        if self.success_depth_rate_m_s < 0.0:
            raise ValueError('success depth rate must be non-negative')
        if self.success_pitch_rad <= 0.0:
            raise ValueError('success_pitch_rad must be positive')
        if (
            not isinstance(self.success_hold_steps, int)
            or self.success_hold_steps <= 0
        ):
            raise ValueError('success_hold_steps must be positive')

    @classmethod
    def from_mapping(cls, values):
        """Create a scenario from a JSON-compatible mapping."""
        if not isinstance(values, dict):
            raise TypeError('scenario values must be a mapping')
        return cls(**values)


@dataclass(frozen=True)
class DepthStatus:
    """Store target-hold progress and an optional terminal reason."""

    success_hold_steps: int
    termination_reason: str | None = None

    @property
    def success(self):
        """Return whether the scenario completed successfully."""
        return self.termination_reason == 'success'


def depth_rate_m_s(state):
    """Return positive-down vehicle depth rate."""
    return ArmsAUVLongitudinalModel.depth_rate_m_s(state)


def initial_state_or_default(initial_state):
    """Return a validated episode initial state."""
    if initial_state is None:
        return ArmsAUVLongitudinalState()
    if not isinstance(initial_state, ArmsAUVLongitudinalState):
        raise TypeError(
            'initial_state must be an ArmsAUVLongitudinalState'
        )
    return initial_state


def evaluate_depth_status(scenario, state, current_hold_steps):
    """Evaluate stable occupancy and safety terminal conditions."""
    if not isinstance(scenario, DepthScenario):
        raise TypeError('scenario must be a DepthScenario')
    if not isinstance(current_hold_steps, int) or current_hold_steps < 0:
        raise ValueError('current_hold_steps must be non-negative')

    stable = (
        abs(scenario.target_depth_m - state.depth_m)
        <= scenario.success_depth_tolerance_m
        and abs(depth_rate_m_s(state))
        <= scenario.success_depth_rate_m_s
        and abs(state.pitch_rad) <= scenario.success_pitch_rad
    )
    hold_steps = current_hold_steps + 1 if stable else 0
    reason = None
    if hold_steps >= scenario.success_hold_steps:
        reason = 'success'
    elif state.depth_m > scenario.maximum_depth_m:
        reason = 'depth_limit'
    elif abs(state.pitch_rad) > scenario.maximum_pitch_rad:
        reason = 'pitch_limit'
    return DepthStatus(
        success_hold_steps=hold_steps,
        termination_reason=reason,
    )


def episode_info(scenario, state, stern_angle_rad, status):
    """Build stable diagnostics shared by all depth tasks."""
    if not isinstance(status, DepthStatus):
        raise TypeError('status must be a DepthStatus')
    return {
        'target_depth_m': scenario.target_depth_m,
        'depth_m': state.depth_m,
        'depth_rate_m_s': depth_rate_m_s(state),
        'pitch_rad': state.pitch_rad,
        'pitch_rate_rad_s': state.pitch_rate_rad_s,
        'stern_angle_rad': float(stern_angle_rad),
        'success_hold_steps': status.success_hold_steps,
        'termination_reason': status.termination_reason,
        'success': status.success,
    }


DepthTaskConfig = DepthScenario
