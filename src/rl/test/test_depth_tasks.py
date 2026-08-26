# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for low-level actuator and high-level reference RL tasks."""

import math

from marine_rl.common.scenario import DepthScenario
from marine_rl.tasks.depth_actuator_control.action import (
    normalized_stern_action,
)
from marine_rl.tasks.depth_actuator_control.env import DepthActuatorEnv
from marine_rl.tasks.depth_reference_planning.env import (
    DepthReferenceEnv,
    DepthReferencePlanningConfig,
)
import numpy as np
import pytest


def test_actuator_task_uses_direct_normalized_stern_action():
    """Low-level actions should map directly to the stern limit."""
    scenario = DepthScenario(max_steps=10, stern_limit_rad=0.3)
    environment = DepthActuatorEnv(scenario=scenario)
    observation, _ = environment.reset()

    next_observation, reward, terminated, truncated, info = (
        environment.step(np.array([1.0]))
    )

    assert observation.shape == (environment.observation_size,)
    assert next_observation.shape == (environment.observation_size,)
    assert info['stern_angle_rad'] == pytest.approx(0.3)
    assert math.isfinite(reward)
    assert not terminated
    assert not truncated


def test_positive_low_level_action_can_drive_positive_down_depth():
    """The direct-control task should expose the model's dive direction."""
    scenario = DepthScenario(
        max_steps=200,
        maximum_pitch_rad=math.pi,
    )
    environment = DepthActuatorEnv(scenario=scenario)
    environment.reset()

    for _ in range(80):
        _, _, terminated, truncated, _ = environment.step([0.4])
        if terminated or truncated:
            break

    assert environment.state.depth_m > 0.0


def test_reference_task_runs_pid_at_a_faster_inner_rate():
    """One planning action should advance several PID-controlled steps."""
    scenario = DepthScenario(max_steps=10)
    config = DepthReferencePlanningConfig(
        scenario=scenario,
        control_substeps=4,
        maximum_reference_rate_m_s=0.25,
    )
    environment = DepthReferenceEnv(config=config)
    observation, info = environment.reset()

    next_observation, reward, terminated, truncated, next_info = (
        environment.step([1.0])
    )

    expected_reference = 4 * scenario.dt * 0.25
    assert observation.shape == (environment.observation_size,)
    assert next_observation.shape == (environment.observation_size,)
    assert info['physics_steps'] == 0
    assert next_info['physics_steps'] == 4
    assert environment.reference_depth_m == pytest.approx(
        expected_reference
    )
    assert next_info['stern_angle_rad'] > 0.0
    assert math.isfinite(reward)
    assert not terminated
    assert not truncated


def test_episode_limit_uses_modern_terminated_truncated_semantics():
    """Time limits should truncate rather than report task termination."""
    environment = DepthActuatorEnv(
        scenario=DepthScenario(max_steps=1),
    )
    environment.reset()

    _, _, terminated, truncated, info = environment.step([0.0])

    assert not terminated
    assert truncated
    assert info['termination_reason'] == 'time_limit'


def test_action_rejects_wrong_width_and_clips_scalar():
    """Action mapping should reject ambiguity and clip valid scalars."""
    assert normalized_stern_action([3.0]) == 1.0
    with pytest.raises(ValueError):
        normalized_stern_action([0.0, 1.0])


def test_former_depth_paths_remain_thin_compatibility_entries():
    """Existing callers should survive the task-directory rename."""
    from marine_rl.tasks.depth_actuator.env import (
        DepthActuatorEnv as FormerActuatorEnv,
    )
    from marine_rl.tasks.depth_common import DepthTaskConfig
    from marine_rl.tasks.depth_reference.env import (
        DepthReferenceEnv as FormerReferenceEnv,
        DepthReferenceTaskConfig,
    )

    task = DepthTaskConfig(max_steps=2)
    assert FormerActuatorEnv(config=task).scenario is task
    reference_config = DepthReferenceTaskConfig(
        task=task,
        control_substeps=2,
    )
    assert reference_config.task is task
    assert FormerReferenceEnv(config=reference_config).scenario is task
