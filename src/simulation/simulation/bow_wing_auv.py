# Copyright 2026 WangHR
# Licensed under the MIT License.

"""
Bow-wing AUV maneuvering model migrated from the Faheem MATLAB scripts.

The original scripts model a bow-wing AUV with fixed surge speed, locked roll,
and coupled sway/heave/pitch/yaw accelerations. This module preserves that
offline maneuvering behavior behind explicit dataclasses so it can be used for
validation experiments without becoming a generic 6DOF vehicle interface.
"""

from dataclasses import dataclass
import math

import numpy as np

from simulation.core.angles import wrap_to_pi


@dataclass(frozen=True)
class BowWingAUVCommand:
    """Store fixed speed and three control-surface angles in radians."""

    surge_m_s: float
    rudder_angle_rad: float = 0.0
    bow_plane_angle_rad: float = 0.0
    stern_plane_angle_rad: float = 0.0

    def __post_init__(self):
        """Reject invalid maneuver commands."""
        values = (
            self.surge_m_s,
            self.rudder_angle_rad,
            self.bow_plane_angle_rad,
            self.stern_plane_angle_rad,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('BowWingAUV command values must be finite')


@dataclass(frozen=True)
class BowWingAUVState:
    """Store the MATLAB ``ROB`` state using SI units and radians."""

    x_m: float = 0.0
    y_m: float = 0.0
    z_m: float = 0.0
    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    heading_rad: float = 0.0
    surge_m_s: float = 0.0
    sway_m_s: float = 0.0
    heave_m_s: float = 0.0
    roll_rate_rad_s: float = 0.0
    pitch_rate_rad_s: float = 0.0
    yaw_rate_rad_s: float = 0.0

    def __post_init__(self):
        """Reject non-finite state values."""
        if not all(math.isfinite(float(value)) for value in self.as_tuple()):
            raise ValueError('BowWingAUV state values must be finite')

    def as_tuple(self):
        """Return the state in the historical MATLAB order."""
        return (
            self.x_m,
            self.y_m,
            self.z_m,
            self.roll_rad,
            self.pitch_rad,
            self.heading_rad,
            self.surge_m_s,
            self.sway_m_s,
            self.heave_m_s,
            self.roll_rate_rad_s,
            self.pitch_rate_rad_s,
            self.yaw_rate_rad_s,
        )

    def as_array(self):
        """Return the state as a numeric vector in MATLAB order."""
        return np.array(self.as_tuple(), dtype=float)


@dataclass(frozen=True)
class BowWingAUVParameters:
    """Store APOR published hull, hydrostatic and hydrodynamic constants."""

    mass_kg: float = 84.71
    weight_n: float = 831.0
    buoyancy_n: float = 831.0
    x_b_m: float = 0.0
    z_b_m: float = 0.0
    x_g_m: float = 0.0
    y_g_m: float = 0.0
    z_g_m: float = 0.0086
    i_yy_kg_m2: float = 30.14
    i_zz_kg_m2: float = 30.14
    x_dot_u: float = -1.3975
    y_dot_v: float = -119.9478
    y_dot_r: float = -2.5300
    z_dot_w: float = -125.7926
    z_dot_q: float = 3.2052
    m_dot_w: float = 3.2052
    m_dot_q: float = -149.8707
    n_dot_v: float = -2.5300
    n_dot_r: float = -1124.9
    y_vv: float = -245.8289
    y_rr: float = 10.6136
    z_ww: float = -318.1349
    z_qq: float = -2.4767
    m_ww: float = -0.6318
    m_qq: float = -242.6739
    n_vv: float = 14.8660
    n_rr: float = -151.5547
    y_uv: float = -122.5729
    y_ur: float = 61.2474
    z_uw: float = -128.4960
    z_uq: float = -6.8432
    m_uw: float = -80.9293
    m_uq: float = -21.7715
    n_uv: float = -75.4729
    n_ur: float = -339.8243
    y_uudr: float = 37.3258
    z_uuds: float = -3.1105
    z_uudb: float = 1.8375
    m_uuds: float = 3.4215
    m_uudb: float = 1.8375
    n_uudr: float = -41.0584


class BowWingAUVModel:
    """Integrate the fixed-surge bow-wing AUV maneuvering equations."""

    def __init__(self, parameters=None):
        """Use the APOR published coefficient set unless overridden."""
        self.parameters = parameters or BowWingAUVParameters()

    def acceleration(self, state, command):
        """Return ``[v_dot, w_dot, q_dot, r_dot]`` for the current state."""
        if not isinstance(state, BowWingAUVState):
            raise TypeError('state must be a BowWingAUVState')
        if not isinstance(command, BowWingAUVCommand):
            raise TypeError('command must be a BowWingAUVCommand')

        p = self.parameters
        mass = p.mass_kg
        u = float(command.surge_m_s)
        v = state.sway_m_s
        w = state.heave_m_s
        q = state.pitch_rate_rad_s
        r = state.yaw_rate_rad_s
        theta = state.pitch_rad

        a_zw = mass - p.z_dot_w
        a_zq = -(mass * p.x_g_m + p.z_dot_q)
        a_zs = p.z_uuds * u * u
        a_zb = p.z_uudb * u * u
        f_z = (
            mass * u * q
            + mass * p.z_g_m * q * q
            - p.x_dot_u * u * q
            + p.z_ww * w * abs(w)
            + p.z_uw * u * w
            + p.z_qq * q * abs(q)
            + p.z_uq * u * q
            + (p.weight_n - p.buoyancy_n) * math.cos(theta)
        )

        a_tw = -(mass * p.x_g_m + p.m_dot_w)
        a_tq = p.i_yy_kg_m2 - p.m_dot_q
        a_ts = p.m_uuds * u * u
        a_tb = p.m_uudb * u * u
        f_t = (
            -mass * p.z_g_m * w * q
            - mass * p.x_g_m * u * q
            - (p.z_dot_w * w + p.z_dot_q * q) * u
            + p.x_dot_u * u * w
            + p.m_ww * w * abs(w)
            + p.m_uw * u * w
            + p.m_qq * q * abs(q)
            + p.m_uq * u * q
            - (p.z_g_m * p.weight_n - p.z_b_m * p.buoyancy_n)
            * math.sin(theta)
            - (p.x_g_m * p.weight_n - p.x_b_m * p.buoyancy_n)
            * math.cos(theta)
        )

        vertical_denominator = a_zw * a_tq - a_zq * a_tw
        b_z = (a_tq * f_z - a_zq * f_t) / vertical_denominator
        b_zb = (a_tq * a_zb - a_zq * a_tb) / vertical_denominator
        b_zs = (a_tq * a_zs - a_zq * a_ts) / vertical_denominator
        b_t = (a_zw * f_t - a_tw * f_z) / vertical_denominator
        b_tb = (a_zw * a_tb - a_tw * a_zb) / vertical_denominator
        b_ts = (a_zw * a_ts - a_tw * a_zs) / vertical_denominator

        a_yv = mass - p.y_dot_v
        a_yr = mass * p.x_g_m - p.y_dot_r
        a_ydr = p.y_uudr * u * u
        f_y = (
            mass * p.y_g_m * r * r
            - mass * u * r
            + p.x_dot_u * u * r
            + p.y_vv * v * abs(v)
            + p.y_uv * u * v
            + p.y_rr * r * abs(r)
            + p.y_ur * u * r
        )

        a_pv = mass * p.x_g_m - p.n_dot_v
        a_pr = p.i_zz_kg_m2 - p.n_dot_r
        a_pdr = p.n_uudr * u * u
        f_p = (
            -mass * p.x_g_m * u * r
            - mass * p.y_g_m * v * r
            + (p.y_dot_v * v + p.y_dot_r * r) * u
            - p.x_dot_u * u * v
            + p.n_vv * v * abs(v)
            + p.n_uv * u * v
            + p.n_rr * r * abs(r)
            + p.n_ur * u * r
        )

        horizontal_denominator = a_yv * a_pr - a_pv * a_yr
        b_y = (a_pr * f_y - a_yr * f_p) / horizontal_denominator
        b_ydr = (
            a_pr * a_ydr - a_yr * a_pdr
        ) / horizontal_denominator
        b_p = (a_yv * f_p - a_pv * f_y) / horizontal_denominator
        b_pdr = (
            a_yv * a_pdr - a_pv * a_ydr
        ) / horizontal_denominator

        return np.array(
            [
                b_y + b_ydr * command.rudder_angle_rad,
                b_z
                + b_zb * command.bow_plane_angle_rad
                + b_zs * command.stern_plane_angle_rad,
                b_t
                + b_tb * command.bow_plane_angle_rad
                + b_ts * command.stern_plane_angle_rad,
                b_p + b_pdr * command.rudder_angle_rad,
            ],
            dtype=float,
        )

    def step(self, state, command, dt):
        """Advance one explicit-Euler step using the Faheem update order."""
        if not isinstance(state, BowWingAUVState):
            raise TypeError('state must be a BowWingAUVState')
        if not isinstance(command, BowWingAUVCommand):
            raise TypeError('command must be a BowWingAUVCommand')
        dt = float(dt)
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError('dt must be finite and positive')

        u = float(command.surge_m_s)
        v_dot, w_dot, q_dot, r_dot = self.acceleration(state, command)
        theta = state.pitch_rad
        psi = state.heading_rad

        x_dot = (
            u * math.cos(psi) * math.cos(theta)
            - state.sway_m_s * math.sin(psi)
            + state.heave_m_s * math.cos(psi) * math.sin(theta)
        )
        y_dot = u * math.sin(psi) + state.sway_m_s * math.cos(psi)
        z_dot = -u * math.sin(theta) + state.heave_m_s * math.cos(theta)

        return BowWingAUVState(
            x_m=state.x_m + x_dot * dt,
            y_m=state.y_m + y_dot * dt,
            z_m=state.z_m + z_dot * dt,
            roll_rad=0.0,
            pitch_rad=wrap_to_pi(
                state.pitch_rad + state.pitch_rate_rad_s * dt
            ),
            heading_rad=wrap_to_pi(
                state.heading_rad + state.yaw_rate_rad_s * dt
            ),
            surge_m_s=u,
            sway_m_s=state.sway_m_s + v_dot * dt,
            heave_m_s=state.heave_m_s + w_dot * dt,
            roll_rate_rad_s=0.0,
            pitch_rate_rad_s=state.pitch_rate_rad_s + q_dot * dt,
            yaw_rate_rad_s=state.yaw_rate_rad_s + r_dot * dt,
        )
