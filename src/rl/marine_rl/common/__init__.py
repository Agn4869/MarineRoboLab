# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Reusable scenario, metric and curriculum contracts."""

from marine_rl.common.curriculum import recommend_depth_stage
from marine_rl.common.metrics import EpisodeSummary
from marine_rl.common.scenario import DepthScenario

__all__ = [
    'DepthScenario',
    'EpisodeSummary',
    'recommend_depth_stage',
]
