# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Weighted task reward adapted from the open AUV-RSControl demo."""

import numpy as np


def compute_rewards(
    positions_m,
    target_positions_m,
    served,
    speeds_m_s,
    scenario,
):
    """Return per-vehicle progress, safety and energy rewards."""
    positions = np.asarray(positions_m, dtype=float)
    targets = np.asarray(target_positions_m, dtype=float)
    speeds = np.asarray(speeds_m_s, dtype=float)
    served = np.asarray(served, dtype=bool)
    diagonal = np.linalg.norm([
        scenario.area_x_m,
        scenario.area_y_m,
        scenario.maximum_depth_m,
    ])
    target_distance = np.linalg.norm(targets - positions, axis=1)
    rewards = -scenario.waypoint_weight * target_distance / diagonal
    rewards += scenario.service_bonus * served.astype(float)
    rewards -= scenario.energy_weight * speeds**2

    for first in range(scenario.vehicle_count):
        for second in range(first + 1, scenario.vehicle_count):
            separation = np.linalg.norm(
                positions[first] - positions[second]
            )
            if separation < scenario.safe_distance_m:
                penalty = scenario.collision_weight * (
                    1.0 - separation / scenario.safe_distance_m
                )
                rewards[first] -= penalty
                rewards[second] -= penalty

    for index, position in enumerate(positions):
        outside = (
            position[0] < 0.0
            or position[0] > scenario.area_x_m
            or position[1] < 0.0
            or position[1] > scenario.area_y_m
            or position[2] < 0.0
            or position[2] > scenario.maximum_depth_m
        )
        if outside:
            rewards[index] -= scenario.boundary_weight
        clearance = min(
            position[2],
            scenario.maximum_depth_m - position[2],
        )
        if clearance < scenario.safe_depth_clearance_m:
            rewards[index] -= scenario.depth_clearance_weight * (
                1.0
                - max(clearance, 0.0)
                / scenario.safe_depth_clearance_m
            )
    return rewards
