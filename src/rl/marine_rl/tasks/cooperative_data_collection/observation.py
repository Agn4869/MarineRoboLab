# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Observations for cooperative AUV data-collection planning."""

import numpy as np


def observation_size(vehicle_count):
    """Return the per-vehicle observation width used by the paper demo."""
    if not isinstance(vehicle_count, int) or vehicle_count <= 0:
        raise ValueError('vehicle_count must be a positive integer')
    return 12 + 3 * (vehicle_count - 1)


def build_observations(
    positions_m,
    headings_rad,
    target_positions_m,
    target_fill_ratio,
    overflow_ratio,
    scenario,
):
    """Build relative-team, target, pose and task-progress features."""
    positions = np.asarray(positions_m, dtype=float)
    headings = np.asarray(headings_rad, dtype=float)
    targets = np.asarray(target_positions_m, dtype=float)
    fills = np.asarray(target_fill_ratio, dtype=float)
    count = scenario.vehicle_count
    if positions.shape != (count, 3) or targets.shape != (count, 3):
        raise ValueError('positions and targets must have shape (N, 3)')
    if headings.shape != (count,) or fills.shape != (count,):
        raise ValueError('headings and fill ratios must have shape (N,)')

    scale = np.array(
        [scenario.area_x_m, scenario.area_y_m, scenario.maximum_depth_m],
        dtype=float,
    )
    rows = []
    for vehicle_index in range(count):
        features = []
        for other_index in range(count):
            if other_index != vehicle_index:
                features.extend(
                    (positions[other_index] - positions[vehicle_index])
                    / scale
                )
        features.extend(
            (targets[vehicle_index] - positions[vehicle_index]) / scale
        )
        features.extend(positions[vehicle_index] / scale)
        features.extend((0.0, 0.0))
        clearance = min(
            positions[vehicle_index, 2],
            scenario.maximum_depth_m - positions[vehicle_index, 2],
        )
        features.append(clearance / scenario.maximum_depth_m)
        features.append(headings[vehicle_index] / np.pi)
        features.append(fills[vehicle_index])
        features.append(float(overflow_ratio))
        rows.append(features)
    return np.asarray(rows, dtype=np.float32)
