# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for the optional minimal PyTorch TD3 training path."""

from importlib.util import find_spec

from marine_rl.algorithms.td3 import ReplayBuffer, TD3Agent, TD3Config
from marine_rl.tasks.cooperative_data_collection.env import (
    DataCollectionScenario,
)
from marine_rl.train_rscontrol_td3 import (
    TD3TrainingConfig,
    train_data_collection_td3,
)
import numpy as np
import pytest


TORCH_AVAILABLE = find_spec('torch') is not None


def test_replay_buffer_validates_and_samples_fixed_width_rows():
    """Replay storage should remain framework-neutral and bounded."""
    replay = ReplayBuffer(state_size=2, action_size=1, capacity=4)
    for index in range(5):
        replay.add(
            [index, index + 1],
            [0.5],
            reward=index,
            next_state=[index + 1, index + 2],
            done=index == 4,
        )
    batch = replay.sample(3, rng=np.random.default_rng(4))

    assert len(replay) == 4
    assert batch[0].shape == (3, 2)
    assert batch[1].shape == (3, 1)
    assert batch[2].shape == (3, 1)


@pytest.mark.skipif(TORCH_AVAILABLE, reason='requires a Torch-free Python')
def test_agent_reports_optional_dependency_clearly():
    """Base ROS environments should import without installing PyTorch."""
    with pytest.raises(RuntimeError, match='optional PyTorch'):
        TD3Agent(state_size=2, action_size=1)


@pytest.mark.skipif(not TORCH_AVAILABLE, reason='PyTorch is optional')
def test_agent_update_save_and_load(tmp_path):
    """One update and checkpoint round trip should preserve actions."""
    config = TD3Config(
        hidden_sizes=(16, 16),
        replay_capacity=32,
        batch_size=4,
        policy_delay=1,
    )
    replay = ReplayBuffer(3, 2, config.replay_capacity)
    rng = np.random.default_rng(2)
    for _ in range(8):
        state = rng.normal(size=3)
        replay.add(
            state,
            rng.uniform(-1.0, 1.0, size=2),
            reward=float(rng.normal()),
            next_state=state + 0.1,
            done=False,
        )
    agent = TD3Agent(3, 2, config, device='cpu', seed=2)
    losses = agent.update(replay, rng=rng)
    expected_action = agent.act([0.1, 0.2, 0.3])
    checkpoint = tmp_path / 'agent.pt'
    agent.save(checkpoint)
    restored = TD3Agent.load(checkpoint, device='cpu')

    assert losses['critic_loss'] >= 0.0
    assert losses['actor_loss'] is not None
    assert np.allclose(
        expected_action,
        restored.act([0.1, 0.2, 0.3]),
    )


@pytest.mark.skipif(not TORCH_AVAILABLE, reason='PyTorch is optional')
def test_short_data_collection_training_loop(tmp_path):
    """Training should create loadable latest and best checkpoints."""
    scenario = DataCollectionScenario(
        sensor_count=4,
        max_steps=5,
        seed=3,
    )
    algorithm = TD3Config(
        hidden_sizes=(16, 16),
        replay_capacity=64,
        batch_size=4,
        policy_delay=1,
    )
    training = TD3TrainingConfig(
        episodes=2,
        warmup_steps=0,
        updates_per_step=1,
        checkpoint_interval=1,
    )
    agent, summaries = train_data_collection_td3(
        scenario,
        algorithm,
        training,
        output_dir=tmp_path,
        seed=3,
        device='cpu',
    )

    assert len(summaries) == 2
    assert agent.update_steps > 0
    assert (tmp_path / 'latest.pt').is_file()
    assert (tmp_path / 'best.pt').is_file()
    curve_path = tmp_path / 'training_curve.jsonl'
    assert curve_path.is_file()
    assert summaries[0]['seed'] == 3
    assert summaries[-1]['update_steps'] == agent.update_steps
    assert summaries[-1]['replay_size'] > 0

    second_agent, second_summaries = train_data_collection_td3(
        scenario,
        algorithm,
        training,
        output_dir=tmp_path / 'repeat',
        seed=3,
        device='cpu',
    )

    assert second_agent.update_steps == agent.update_steps
    assert second_summaries == summaries
