# Copyright 2026 WangHR
# Licensed under the MIT License.

"""High-level reference actions for cooperative AUV planning."""

from dataclasses import dataclass
import math

import numpy as np


ACTION_SIZE = 3


@dataclass(frozen=True)
class ReferenceActions:
    """Store decoded depth-rate, yaw-rate and speed references."""

    depth_rate_m_s: np.ndarray
    yaw_rate_rad_s: np.ndarray
    speed_m_s: np.ndarray


def decode_actions(actions, scenario):
    """Clip normalized actions and decode physical references."""
    values = np.asarray(actions, dtype=float)
    expected_shape = (scenario.vehicle_count, ACTION_SIZE)
    if values.shape != expected_shape:
        raise ValueError(
            f'actions must have shape {expected_shape}, got {values.shape}'
        )
    if not np.all(np.isfinite(values)):
        raise ValueError('actions must contain finite values')

    values = np.clip(values, -1.0, 1.0)
    speed_range = scenario.maximum_speed_m_s - scenario.minimum_speed_m_s
    speed = scenario.minimum_speed_m_s + 0.5 * (values[:, 2] + 1.0) * (
        speed_range
    )
    if not math.isfinite(float(speed_range)):
        raise ValueError('scenario speed range must be finite')
    return ReferenceActions(
        depth_rate_m_s=(
            values[:, 0] * scenario.maximum_depth_rate_m_s
        ),
        yaw_rate_rad_s=(
            values[:, 1] * scenario.maximum_yaw_rate_rad_s
        ),
        speed_m_s=speed,
    )
