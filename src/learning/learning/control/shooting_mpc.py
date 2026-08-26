# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Readable derivative-free shooting MPC for an S175-style rudder."""

from dataclasses import dataclass
import math

import numpy as np

from simulation.core.angles import shortest_angle_difference_rad
from simulation.core.simulator_3dof import PlanarSimulator3DOF
from simulation.dynamics.s175_identified_3dof import (
    S175PwmRudderCommand,
)


@dataclass(frozen=True)
class MPCReference3DOF:
    """Store one local position, heading, and surge-speed reference."""

    north_m: float
    east_m: float
    heading_rad: float
    surge_speed_m_s: float


@dataclass(frozen=True)
class ShootingMPCConfig:
    """Configure the prediction horizon, search, limits, and cost."""

    horizon: int = 12
    search_iterations: int = 4
    candidate_count: int = 24
    initial_noise_rad: float = 0.15
    rudder_limit_rad: float = math.radians(35.0)
    rudder_rate_limit_rad_s: float = math.radians(20.0)
    fixed_pwm_us: float = 1300.0
    position_weight: float = 2.0
    heading_weight: float = 18.0
    surge_weight: float = 1.0
    yaw_rate_weight: float = 1.0
    rudder_weight: float = 0.05
    rudder_rate_weight: float = 0.2


@dataclass(frozen=True)
class ShootingMPCResult:
    """Return the first command, best cost, and predicted rudder sequence."""

    command: S175PwmRudderCommand
    predicted_cost: float
    rudder_sequence_rad: np.ndarray


class S175ShootingMPC:
    """
    Choose an S175 rudder command by repeated forward simulation.

    The acceleration model may be the deterministic S175 equations, the
    exported parameter branch, or a future full PINN. All of them remain
    interchangeable because they return the same three accelerations.
    """

    def __init__(self, acceleration_model, config=None, seed=7):
        """Store the prediction model and initialize a reproducible search."""
        self.acceleration_model = acceleration_model
        self.config = config or ShootingMPCConfig()
        _validate_config(self.config)
        self.simulator = PlanarSimulator3DOF(acceleration_model)
        self.random = np.random.default_rng(int(seed))
        self.previous_solution = np.zeros(self.config.horizon)
        self.previous_rudder = 0.0

    def reset(self):
        """Clear warm-start and previous-rudder state."""
        self.previous_solution = np.zeros(self.config.horizon)
        self.previous_rudder = 0.0

    def solve(self, state, reference, dt):
        """Search rudder sequences and return the first optimal command."""
        if not isinstance(reference, MPCReference3DOF):
            raise TypeError('reference must be an MPCReference3DOF')
        dt = float(dt)
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError('dt must be finite and positive')

        center = self.previous_solution.copy()
        best_sequence = self._rate_limited(center, dt)
        best_cost = self._rollout_cost(
            state,
            best_sequence,
            reference,
            dt,
        )

        zero_sequence = self._rate_limited(
            np.zeros(self.config.horizon),
            dt,
        )
        zero_cost = self._rollout_cost(
            state,
            zero_sequence,
            reference,
            dt,
        )
        if zero_cost < best_cost:
            best_sequence = zero_sequence
            best_cost = zero_cost

        noise = self.config.initial_noise_rad
        for _ in range(self.config.search_iterations):
            candidates = center + self.random.normal(
                0.0,
                noise,
                size=(
                    self.config.candidate_count,
                    self.config.horizon,
                ),
            )
            candidates[0] = center
            for raw_sequence in candidates:
                sequence = self._rate_limited(raw_sequence, dt)
                cost = self._rollout_cost(
                    state,
                    sequence,
                    reference,
                    dt,
                )
                if cost < best_cost:
                    best_cost = cost
                    best_sequence = sequence
            center = best_sequence
            noise *= 0.75

        first_rudder = float(best_sequence[0])
        self.previous_solution = np.concatenate(
            [best_sequence[1:], best_sequence[-1:]]
        )
        self.previous_rudder = first_rudder
        command = S175PwmRudderCommand(
            pwm_us=self.config.fixed_pwm_us,
            rudder_angle_rad=first_rudder,
        )
        return ShootingMPCResult(
            command=command,
            predicted_cost=float(best_cost),
            rudder_sequence_rad=best_sequence.copy(),
        )

    def _rate_limited(self, raw_sequence, dt):
        limit = self.config.rudder_limit_rad
        maximum_step = self.config.rudder_rate_limit_rad_s * dt
        result = np.zeros(self.config.horizon)
        current = self.previous_rudder
        for index, raw_value in enumerate(raw_sequence):
            target = min(max(float(raw_value), -limit), limit)
            change = min(
                max(target - current, -maximum_step),
                maximum_step,
            )
            current = min(max(current + change, -limit), limit)
            result[index] = current
        return result

    def _rollout_cost(self, initial_state, sequence, reference, dt):
        state = initial_state
        total_cost = 0.0
        previous_rudder = self.previous_rudder
        for rudder in sequence:
            command = S175PwmRudderCommand(
                pwm_us=self.config.fixed_pwm_us,
                rudder_angle_rad=float(rudder),
            )
            state = self.simulator.step(state, command, dt)
            north_error = state.pose_ned[0] - reference.north_m
            east_error = state.pose_ned[1] - reference.east_m
            heading_error = shortest_angle_difference_rad(
                state.pose_ned[2],
                reference.heading_rad,
            )
            surge_error = (
                state.velocity_frd[0] - reference.surge_speed_m_s
            )
            yaw_rate = state.velocity_frd[2]
            rudder_change = float(rudder) - previous_rudder
            total_cost += (
                self.config.position_weight
                * (north_error**2 + east_error**2)
                + self.config.heading_weight * heading_error**2
                + self.config.surge_weight * surge_error**2
                + self.config.yaw_rate_weight * yaw_rate**2
                + self.config.rudder_weight * float(rudder) ** 2
                + self.config.rudder_rate_weight * rudder_change**2
            )
            previous_rudder = float(rudder)
        return total_cost


def _validate_config(config):
    integers = (config.horizon, config.search_iterations, config.candidate_count)
    if any(not isinstance(value, int) or value <= 0 for value in integers):
        raise ValueError('MPC horizon and search counts must be positive')
    positive_values = (
        config.initial_noise_rad,
        config.rudder_limit_rad,
        config.rudder_rate_limit_rad_s,
    )
    if any(
        not math.isfinite(float(value)) or value <= 0.0
        for value in positive_values
    ):
        raise ValueError('MPC noise and rudder limits must be positive')
