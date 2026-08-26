# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Deterministic policies for smoke tests and algorithm comparisons."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class DepthActuatorPolicy:
    """Map depth error and motion directly to normalized stern action."""

    depth_gain: float = 0.8
    depth_rate_gain: float = 0.8
    pitch_gain: float = 1.0
    pitch_rate_gain: float = 0.4

    def __call__(self, observation):
        """Return one clipped direct-actuator action."""
        values = np.asarray(observation, dtype=float).reshape(-1)
        if values.size < 4 or not np.all(np.isfinite(values)):
            raise ValueError('depth actuator observation is invalid')
        action = (
            self.depth_gain * values[0]
            - self.depth_rate_gain * values[1]
            - self.pitch_gain * values[2]
            - self.pitch_rate_gain * values[3]
        )
        return np.array([np.clip(action, -1.0, 1.0)], dtype=float)


@dataclass(frozen=True)
class DepthReferencePolicy:
    """Move a depth reference toward the mission target at bounded rate."""

    reference_gain: float = 1.0

    def __call__(self, observation):
        """Return one clipped reference-rate action."""
        values = np.asarray(observation, dtype=float).reshape(-1)
        if values.size < 3 or not np.all(np.isfinite(values)):
            raise ValueError('depth reference observation is invalid')
        action = self.reference_gain * values[1]
        return np.array([np.clip(action, -1.0, 1.0)], dtype=float)


@dataclass(frozen=True)
class CooperativeTargetPolicy:
    """Steer each ideal AUV toward its currently assigned sensor node."""

    vehicle_count: int
    area_x_m: float
    area_y_m: float
    maximum_depth_m: float
    maximum_yaw_rate_rad_s: float

    def __post_init__(self):
        """Validate dimensions used to decode normalized observations."""
        values = (
            self.area_x_m,
            self.area_y_m,
            self.maximum_depth_m,
            self.maximum_yaw_rate_rad_s,
        )
        if not isinstance(self.vehicle_count, int) or self.vehicle_count <= 0:
            raise ValueError('vehicle_count must be positive')
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('policy geometry values must be finite')
        if any(value <= 0.0 for value in values):
            raise ValueError('policy geometry values must be positive')

    def __call__(self, observation):
        """Return normalized depth-rate, yaw-rate and speed references."""
        values = np.asarray(observation, dtype=float)
        expected_rows = self.vehicle_count
        if values.ndim != 2 or values.shape[0] != expected_rows:
            raise ValueError('cooperative observation must have shape (N, D)')
        offset = 3 * (self.vehicle_count - 1)
        if values.shape[1] < offset + 12:
            raise ValueError('cooperative observation width is invalid')

        actions = np.zeros((self.vehicle_count, 3), dtype=float)
        for index in range(self.vehicle_count):
            target_normalized = values[index, offset:offset + 3]
            target_delta = target_normalized * np.array([
                self.area_x_m,
                self.area_y_m,
                self.maximum_depth_m,
            ])
            heading = values[index, offset + 9] * np.pi
            desired_heading = math.atan2(
                target_delta[1],
                target_delta[0],
            )
            heading_error = _wrap_to_pi(desired_heading - heading)
            actions[index, 0] = np.clip(
                2.0 * target_normalized[2],
                -1.0,
                1.0,
            )
            actions[index, 1] = np.clip(
                heading_error / self.maximum_yaw_rate_rad_s,
                -1.0,
                1.0,
            )
            horizontal_distance = np.linalg.norm(target_delta[:2])
            actions[index, 2] = 1.0 if horizontal_distance > 25.0 else -0.5
        return actions


def _wrap_to_pi(angle_rad):
    return (float(angle_rad) + math.pi) % (2.0 * math.pi) - math.pi
