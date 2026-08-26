# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Minimal high-level data-collection environment from AUV-RSControl."""

from dataclasses import dataclass
import math

from marine_rl.tasks.cooperative_data_collection.action import (
    ACTION_SIZE,
    decode_actions,
)
from marine_rl.tasks.cooperative_data_collection.observation import (
    build_observations,
    observation_size,
)
from marine_rl.tasks.cooperative_data_collection.reward import (
    compute_rewards,
)
import numpy as np


@dataclass(frozen=True)
class DataCollectionScenario:
    """Configure the paper-inspired ideal high-level planning baseline."""

    vehicle_count: int = 2
    sensor_count: int = 24
    area_x_m: float = 200.0
    area_y_m: float = 200.0
    maximum_depth_m: float = 60.0
    collection_radius_m: float = 18.0
    safe_distance_m: float = 10.0
    safe_depth_clearance_m: float = 8.0
    dt: float = 1.0
    max_steps: int = 300
    maximum_depth_rate_m_s: float = 0.8
    maximum_yaw_rate_rad_s: float = 0.15
    minimum_speed_m_s: float = 1.2
    maximum_speed_m_s: float = 2.2
    node_buffer_capacity: float = 5000.0
    node_arrival_per_step: float = 8.0
    target_distance_weight: float = 0.05
    waypoint_weight: float = 40.0
    service_bonus: float = 40.0
    collision_weight: float = 5.0
    boundary_weight: float = 12.0
    depth_clearance_weight: float = 12.0
    energy_weight: float = 0.01
    seed: int = 7

    def __post_init__(self):
        """Validate counts, geometry and reward values."""
        for name in ('vehicle_count', 'sensor_count', 'max_steps', 'seed'):
            value = getattr(self, name)
            minimum = 0 if name == 'seed' else 1
            if not isinstance(value, int) or value < minimum:
                raise ValueError(f'{name} must be an integer >= {minimum}')
        if self.sensor_count < self.vehicle_count:
            raise ValueError('sensor_count must cover every vehicle target')
        values = (
            self.area_x_m,
            self.area_y_m,
            self.maximum_depth_m,
            self.collection_radius_m,
            self.safe_distance_m,
            self.safe_depth_clearance_m,
            self.dt,
            self.maximum_depth_rate_m_s,
            self.maximum_yaw_rate_rad_s,
            self.minimum_speed_m_s,
            self.maximum_speed_m_s,
            self.node_buffer_capacity,
            self.node_arrival_per_step,
            self.target_distance_weight,
            self.waypoint_weight,
            self.service_bonus,
            self.collision_weight,
            self.boundary_weight,
            self.depth_clearance_weight,
            self.energy_weight,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('scenario floating-point values must be finite')
        if any(value <= 0.0 for value in values[:13]):
            raise ValueError('geometry and motion settings must be positive')
        minimum_span = 2.0 * self.safe_distance_m
        if self.area_x_m <= minimum_span or self.area_y_m <= minimum_span:
            raise ValueError('horizontal area must exceed safety margins')
        if self.maximum_depth_m <= minimum_span:
            raise ValueError('maximum depth must exceed safety margins')
        if self.minimum_speed_m_s > self.maximum_speed_m_s:
            raise ValueError('minimum speed exceeds maximum speed')
        if any(value < 0.0 for value in values[13:]):
            raise ValueError(
                'priority and reward weights must be non-negative'
            )

    @classmethod
    def from_mapping(cls, values):
        """Create a scenario from a JSON-compatible mapping."""
        if not isinstance(values, dict):
            raise TypeError('data-collection values must be a mapping')
        return cls(**values)


class CooperativeDataCollectionEnv:
    """Plan AUV references above an injectable ideal execution boundary."""

    action_size = ACTION_SIZE

    def __init__(
        self,
        scenario=None,
        reference_executor=None,
        position_observer=None,
    ):
        """Store the scenario without importing a heavy 6DOF simulator."""
        self.scenario = scenario or DataCollectionScenario()
        if not isinstance(self.scenario, DataCollectionScenario):
            raise TypeError('scenario must be a DataCollectionScenario')
        self.reference_executor = (
            reference_executor or execute_ideal_references
        )
        if not callable(self.reference_executor):
            raise TypeError('reference_executor must be callable')
        self.position_observer = position_observer or observe_true_positions
        if not callable(self.position_observer):
            raise TypeError('position_observer must be callable')
        self.observation_size = observation_size(
            self.scenario.vehicle_count
        )
        self._rng = np.random.default_rng(self.scenario.seed)
        self._done = True

    def reset(self, *, seed=None):
        """Create sensor nodes, vehicles and initial target assignments."""
        if seed is not None:
            if not isinstance(seed, int) or seed < 0:
                raise ValueError('seed must be a non-negative integer')
            self._rng = np.random.default_rng(seed)
        margin = self.scenario.safe_distance_m
        self._sensor_positions_m = np.column_stack((
            self._rng.uniform(
                margin,
                self.scenario.area_x_m - margin,
                self.scenario.sensor_count,
            ),
            self._rng.uniform(
                margin,
                self.scenario.area_y_m - margin,
                self.scenario.sensor_count,
            ),
            self._rng.uniform(
                margin,
                self.scenario.maximum_depth_m - margin,
                self.scenario.sensor_count,
            ),
        ))
        y_positions = np.linspace(
            margin * 2.0,
            self.scenario.area_y_m - margin * 2.0,
            self.scenario.vehicle_count,
        )
        self._positions_m = np.column_stack((
            np.full(self.scenario.vehicle_count, margin * 2.0),
            y_positions,
            np.full(
                self.scenario.vehicle_count,
                self.scenario.maximum_depth_m * 0.5,
            ),
        ))
        self._headings_rad = np.zeros(self.scenario.vehicle_count)
        if hasattr(self.reference_executor, 'reset'):
            self.reference_executor.reset(
                self._positions_m,
                self._headings_rad,
                self.scenario,
                seed=seed,
            )
        if hasattr(self.position_observer, 'reset'):
            self.position_observer.reset(seed=seed)
        self._node_buffers = self._rng.uniform(
            0.0,
            self.scenario.node_buffer_capacity * 0.2,
            self.scenario.sensor_count,
        )
        self._target_indices = np.zeros(
            self.scenario.vehicle_count,
            dtype=int,
        )
        self._served_nodes = 0
        self._steps = 0
        self._cumulative_energy = 0.0
        self._done = False
        self._select_targets()
        observation = self._observation()
        info = self._info(
            per_vehicle_reward=np.zeros(self.scenario.vehicle_count),
            served=np.zeros(self.scenario.vehicle_count, dtype=bool),
        )
        return observation, info

    def step(self, actions):
        """Advance ideal reference execution by one high-level step."""
        if self._done:
            raise RuntimeError('reset must be called before step')
        references = decode_actions(actions, self.scenario)
        self._positions_m, self._headings_rad = self.reference_executor(
            self._positions_m,
            self._headings_rad,
            references,
            self.scenario,
        )
        self._cumulative_energy += float(np.sum(
            references.speed_m_s**2 * self.scenario.dt
        ))
        self._node_buffers = np.minimum(
            self.scenario.node_buffer_capacity,
            self._node_buffers + self.scenario.node_arrival_per_step,
        )
        targets = self._sensor_positions_m[self._target_indices]
        distance = np.linalg.norm(targets - self._positions_m, axis=1)
        served = distance <= self.scenario.collection_radius_m
        self._served_nodes += int(np.count_nonzero(served))
        self._node_buffers[self._target_indices[served]] = 0.0
        rewards = compute_rewards(
            self._positions_m,
            targets,
            served,
            references.speed_m_s,
            self.scenario,
        )
        self._steps += 1
        safety_failure = self._has_boundary_violation()
        terminated = bool(safety_failure)
        truncated = self._steps >= self.scenario.max_steps and not terminated
        self._done = terminated or truncated
        if not self._done:
            self._select_targets()
        observation = self._observation()
        info = self._info(rewards, served)
        if terminated:
            info['termination_reason'] = 'safety_limit'
        elif truncated:
            info['termination_reason'] = 'time_limit'
        return (
            observation,
            float(np.mean(rewards)),
            terminated,
            truncated,
            info,
        )

    def _select_targets(self):
        distances = np.linalg.norm(
            self._sensor_positions_m[None, :, :]
            - self._positions_m[:, None, :],
            axis=2,
        )
        diagonal = np.linalg.norm([
            self.scenario.area_x_m,
            self.scenario.area_y_m,
            self.scenario.maximum_depth_m,
        ])
        fill = self._node_buffers / self.scenario.node_buffer_capacity
        score = fill[None, :] - (
            self.scenario.target_distance_weight * distances / diagonal
        )
        used = set()
        for vehicle_index in range(self.scenario.vehicle_count):
            order = np.argsort(score[vehicle_index])[::-1]
            target = next(
                int(index) for index in order if int(index) not in used
            )
            self._target_indices[vehicle_index] = target
            used.add(target)

    def _observation(self):
        observed_positions = np.asarray(
            self.position_observer(self._positions_m),
            dtype=float,
        )
        if observed_positions.shape != self._positions_m.shape:
            raise ValueError('position observer returned an invalid shape')
        if not np.all(np.isfinite(observed_positions)):
            raise ValueError('position observer returned non-finite values')
        self._observed_positions_m = observed_positions
        targets = self._sensor_positions_m[self._target_indices]
        fills = (
            self._node_buffers[self._target_indices]
            / self.scenario.node_buffer_capacity
        )
        overflow_ratio = float(np.mean(
            self._node_buffers >= self.scenario.node_buffer_capacity
        ))
        return build_observations(
            observed_positions,
            self._headings_rad,
            targets,
            fills,
            overflow_ratio,
            self.scenario,
        )

    def _has_boundary_violation(self):
        position = self._positions_m
        return bool(
            np.any(position[:, 0] < 0.0)
            or np.any(position[:, 0] > self.scenario.area_x_m)
            or np.any(position[:, 1] < 0.0)
            or np.any(position[:, 1] > self.scenario.area_y_m)
            or np.any(position[:, 2] < 0.0)
            or np.any(position[:, 2] > self.scenario.maximum_depth_m)
        )

    def _collision_pairs(self):
        pairs = 0
        for first in range(self.scenario.vehicle_count):
            for second in range(first + 1, self.scenario.vehicle_count):
                distance = np.linalg.norm(
                    self._positions_m[first] - self._positions_m[second]
                )
                if distance < self.scenario.safe_distance_m:
                    pairs += 1
        return pairs

    def _info(self, per_vehicle_reward, served):
        targets = self._sensor_positions_m[self._target_indices]
        distance = np.linalg.norm(targets - self._positions_m, axis=1)
        return {
            'step': self._steps,
            'served_nodes': self._served_nodes,
            'served_this_step': int(np.count_nonzero(served)),
            'collision_pairs': self._collision_pairs(),
            'boundary_violation': self._has_boundary_violation(),
            'cumulative_energy': self._cumulative_energy,
            'mean_target_distance_m': float(np.mean(distance)),
            'per_vehicle_reward': np.asarray(
                per_vehicle_reward,
                dtype=float,
            ).tolist(),
            'positions_m': self._positions_m.tolist(),
            'observed_positions_m': self._observed_positions_m.tolist(),
            'target_positions_m': targets.tolist(),
            'termination_reason': None,
            'success': False,
        }


def _wrap_to_pi(angle_rad):
    return (np.asarray(angle_rad) + np.pi) % (2.0 * np.pi) - np.pi


def execute_ideal_references(
    positions_m,
    headings_rad,
    references,
    scenario,
):
    """Advance the paper's ideal high-level reference execution baseline."""
    positions = np.asarray(positions_m, dtype=float).copy()
    headings = _wrap_to_pi(
        np.asarray(headings_rad, dtype=float)
        + references.yaw_rate_rad_s * scenario.dt
    )
    positions[:, 0] += (
        references.speed_m_s * np.cos(headings) * scenario.dt
    )
    positions[:, 1] += (
        references.speed_m_s * np.sin(headings) * scenario.dt
    )
    positions[:, 2] += references.depth_rate_m_s * scenario.dt
    return positions, headings


def observe_true_positions(positions_m):
    """Return a defensive copy for the default perfect observation path."""
    return np.asarray(positions_m, dtype=float).copy()
