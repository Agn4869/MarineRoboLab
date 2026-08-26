# Copyright 2026 WangHR
# Licensed under the MIT License.

"""
Longitudinal ArmsAUV dynamics for deterministic depth-control tests.

The model is the surge-heave-pitch slice of the historical ArmsAUV model.
Depth is positive down in NED and body velocities follow FRD conventions.
It intentionally does not claim to be a general six-degree-of-freedom model.
"""

from dataclasses import dataclass
import math

import numpy as np

from simulation.core.angles import wrap_to_pi


@dataclass(frozen=True)
class ArmsAUVLongitudinalState:
    """Store positive-down depth and longitudinal FRD states."""

    depth_m: float = 0.0
    pitch_rad: float = 0.0
    surge_m_s: float = 0.0
    heave_m_s: float = 0.0
    pitch_rate_rad_s: float = 0.0

    def __post_init__(self):
        """Reject non-finite state values and negative depth."""
        values = (
            self.depth_m,
            self.pitch_rad,
            self.surge_m_s,
            self.heave_m_s,
            self.pitch_rate_rad_s,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('ArmsAUV state values must be finite')
        if self.depth_m < 0.0:
            raise ValueError('depth_m must be non-negative')


@dataclass(frozen=True)
class ArmsAUVCommand:
    """Store longitudinal propulsion force and stern-plane angle."""

    propeller_force_n: float = 2.4
    stern_angle_rad: float = 0.0

    def __post_init__(self):
        """Reject non-finite actuator commands."""
        values = (self.propeller_force_n, self.stern_angle_rad)
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('ArmsAUV command values must be finite')


class ArmsAUVLongitudinalModel:
    """Advance the historical ArmsAUV longitudinal state."""

    MASS_KG = 8.25
    WEIGHT_N = 81.0
    CENTER_OF_GRAVITY_Z_M = 0.003
    PITCH_INERTIA_KG_M2 = 0.50789 * 2.0

    X_DOT_U = -0.8362
    Z_DOT_W = -13.142
    Z_DOT_Q = 0.2693
    M_DOT_W = -0.1343
    M_DOT_Q = -0.804

    X_UU = -2.0558
    Z_W = -25.189
    Z_Q = -20.746
    M_W = 3.2826
    M_Q = -4.325
    Z_UU_STERN = -7.6
    M_UU_STERN = -2.7

    def __init__(self):
        """Precompute the constant longitudinal mass matrix."""
        mass = self.MASS_KG
        zg = self.CENTER_OF_GRAVITY_Z_M
        self._mass_matrix = np.array(
            [
                [mass - self.X_DOT_U, 0.0, mass * zg],
                [0.0, mass - self.Z_DOT_W, -self.Z_DOT_Q],
                [
                    mass * zg,
                    -self.M_DOT_W,
                    self.PITCH_INERTIA_KG_M2 - self.M_DOT_Q,
                ],
            ],
            dtype=float,
        )

    @staticmethod
    def depth_rate_m_s(state):
        """Return positive-down depth rate from the current state."""
        return (
            -state.surge_m_s * math.sin(state.pitch_rad)
            + state.heave_m_s * math.cos(state.pitch_rad)
        )

    def acceleration(self, state, command):
        """Return ``[u_dot, w_dot, q_dot]`` in FRD coordinates."""
        if not isinstance(state, ArmsAUVLongitudinalState):
            raise TypeError('state must be an ArmsAUVLongitudinalState')
        if not isinstance(command, ArmsAUVCommand):
            raise TypeError('command must be an ArmsAUVCommand')

        mass = self.MASS_KG
        zg = self.CENTER_OF_GRAVITY_Z_M
        u = state.surge_m_s
        w = state.heave_m_s
        q = state.pitch_rate_rad_s
        stern = command.stern_angle_rad

        rhs = np.array(
            [
                -mass * w * q
                + self.X_UU * u * abs(u)
                + command.propeller_force_n,
                mass * u * q
                + mass * zg * q * q
                + self.Z_W * w
                + self.Z_Q * q
                + self.Z_UU_STERN * u * u * stern,
                -zg * self.WEIGHT_N * math.sin(state.pitch_rad)
                + self.M_W * w
                + self.M_Q * q
                + self.M_UU_STERN * u * u * stern,
            ],
            dtype=float,
        )
        return np.linalg.solve(self._mass_matrix, rhs)

    def step(self, state, command, dt):
        """Advance one explicit-Euler step with positive ``dt``."""
        dt = float(dt)
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError('dt must be finite and positive')

        acceleration = self.acceleration(state, command)
        depth_rate = self.depth_rate_m_s(state)
        return ArmsAUVLongitudinalState(
            depth_m=max(0.0, state.depth_m + depth_rate * dt),
            pitch_rad=wrap_to_pi(
                state.pitch_rad + state.pitch_rate_rad_s * dt
            ),
            surge_m_s=state.surge_m_s + acceleration[0] * dt,
            heave_m_s=state.heave_m_s + acceleration[1] * dt,
            pitch_rate_rad_s=(
                state.pitch_rate_rad_s + acceleration[2] * dt
            ),
        )
