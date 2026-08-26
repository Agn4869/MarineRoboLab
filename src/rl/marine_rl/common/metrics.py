# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Shared episode summaries for depth-control comparisons."""

from dataclasses import asdict, dataclass

import numpy as np


@dataclass(frozen=True)
class EpisodeSummary:
    """Store comparable reach, overshoot, hold and terminal metrics."""

    steps: int
    cumulative_reward: float
    final_depth_m: float
    maximum_depth_m: float
    peak_overshoot_m: float
    mean_absolute_depth_error_m: float
    first_hit_step: int | None
    termination_reason: str | None
    success: bool

    def as_dict(self):
        """Return a JSON-compatible representation."""
        return asdict(self)


def summarize_episode(rows, *, target_depth_m, tolerance_m):
    """Summarize rollout rows containing reward and depth diagnostics."""
    if not rows:
        raise ValueError('rows must contain at least one transition')
    target_depth_m = float(target_depth_m)
    tolerance_m = float(tolerance_m)
    if tolerance_m <= 0.0:
        raise ValueError('tolerance_m must be positive')

    depths = np.asarray(
        [float(row['depth_m']) for row in rows],
        dtype=float,
    )
    rewards = np.asarray(
        [float(row['reward']) for row in rows],
        dtype=float,
    )
    errors = np.abs(depths - target_depth_m)
    hit_indices = np.flatnonzero(errors <= tolerance_m)
    first_hit_step = None
    if hit_indices.size:
        first_hit_step = int(rows[int(hit_indices[0])]['step'])

    final_row = rows[-1]
    maximum_depth = float(np.max(depths))
    return EpisodeSummary(
        steps=int(final_row['step']),
        cumulative_reward=float(np.sum(rewards)),
        final_depth_m=float(depths[-1]),
        maximum_depth_m=maximum_depth,
        peak_overshoot_m=max(0.0, maximum_depth - target_depth_m),
        mean_absolute_depth_error_m=float(np.mean(errors)),
        first_hit_step=first_hit_step,
        termination_reason=final_row.get('termination_reason'),
        success=bool(final_row.get('success', False)),
    )
