# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for shared episode utilities and algorithm settings."""

from marine_rl.algorithms.ppo import PPOConfig
from marine_rl.algorithms.td3 import TD3Config
from marine_rl.common.curriculum import recommend_depth_stage
from marine_rl.common.metrics import summarize_episode
import pytest


def test_episode_summary_and_curriculum_share_one_contract():
    """Metrics should drive the small reach-then-hold curriculum."""
    rows = [
        {
            'step': 1,
            'reward': -1.0,
            'depth_m': 0.8,
            'termination_reason': None,
            'success': False,
        },
        {
            'step': 2,
            'reward': 2.0,
            'depth_m': 1.0,
            'termination_reason': 'success',
            'success': True,
        },
    ]
    summary = summarize_episode(
        rows,
        target_depth_m=1.0,
        tolerance_m=0.05,
    )

    assert summary.cumulative_reward == pytest.approx(1.0)
    assert summary.first_hit_step == 2
    assert recommend_depth_stage(summary) == 'complete'


def test_algorithm_configs_validate_without_importing_torch():
    """Algorithm modules should remain lightweight configuration code."""
    assert TD3Config.from_mapping({'hidden_sizes': [32, 32]}).hidden_sizes == (
        32,
        32,
    )
    assert PPOConfig().batch_size == 64
    with pytest.raises(ValueError):
        TD3Config(batch_size=100, replay_capacity=10)
    with pytest.raises(ValueError):
        PPOConfig(clip_ratio=0.0)
