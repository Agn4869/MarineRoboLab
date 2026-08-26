# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Compatibility imports for the former shared depth-task module."""

from marine_rl.common.scenario import (
    depth_rate_m_s,
    DepthScenario,
    DepthStatus,
    DepthTaskConfig,
    episode_info,
    evaluate_depth_status,
    initial_state_or_default,
)

__all__ = [
    'DepthScenario',
    'DepthStatus',
    'DepthTaskConfig',
    'depth_rate_m_s',
    'episode_info',
    'evaluate_depth_status',
    'initial_state_or_default',
]
