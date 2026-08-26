# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for the minimal AUV-RSControl data-collection application."""

from importlib.util import find_spec

from marine_rl.evaluation.rollout import rollout
from marine_rl.evaluation.rscontrol_demo import run_demo
from marine_rl.policies.baselines import CooperativeTargetPolicy
from marine_rl.tasks.cooperative_data_collection.action import (
    decode_actions,
)
from marine_rl.tasks.cooperative_data_collection.env import (
    CooperativeDataCollectionEnv,
    DataCollectionScenario,
)
from marine_rl.tasks.cooperative_data_collection.execution import (
    build_execution_components,
    DataCollectionExecutionConfig,
)
import numpy as np
import pytest


PVS_AVAILABLE = find_spec('python_vehicle_simulator') is not None


def test_data_collection_observation_and_action_contracts():
    """The paper task should expose one row and three actions per AUV."""
    scenario = DataCollectionScenario(max_steps=5)
    environment = CooperativeDataCollectionEnv(scenario)
    observation, info = environment.reset(seed=3)

    assert observation.shape == (2, 15)
    assert info['served_nodes'] == 0
    references = decode_actions(np.zeros((2, 3)), scenario)
    assert references.speed_m_s == pytest.approx([1.7, 1.7])


def test_target_policy_runs_a_safe_repeatable_rollout():
    """The ideal paper baseline should run without a 6DOF dependency."""
    scenario = DataCollectionScenario(max_steps=40, seed=11)
    environment = CooperativeDataCollectionEnv(scenario)
    policy = CooperativeTargetPolicy(
        vehicle_count=scenario.vehicle_count,
        area_x_m=scenario.area_x_m,
        area_y_m=scenario.area_y_m,
        maximum_depth_m=scenario.maximum_depth_m,
        maximum_yaw_rate_rad_s=scenario.maximum_yaw_rate_rad_s,
    )
    rows = rollout(
        environment,
        policy,
        reset_options={'seed': 11},
    )

    assert rows
    assert not rows[-1]['boundary_violation']
    assert rows[-1]['collision_pairs'] == 0
    assert rows[-1]['served_nodes'] >= 1


def test_demo_returns_compact_comparable_metrics():
    """The console application should expose task and safety evidence."""
    result = run_demo(
        DataCollectionScenario(max_steps=60),
        seed=7,
    )

    assert result['steps'] == 60
    assert result['served_nodes'] >= 1
    assert result['boundary_violation'] is False


def test_reference_execution_can_be_replaced_without_task_changes():
    """A future simulation adapter should plug into one narrow boundary."""
    calls = []

    def stationary_executor(positions, headings, references, scenario):
        calls.append((references, scenario))
        return positions.copy(), headings.copy()

    scenario = DataCollectionScenario(max_steps=2)
    environment = CooperativeDataCollectionEnv(
        scenario,
        reference_executor=stationary_executor,
    )
    observation, _ = environment.reset(seed=2)
    next_observation, _, _, _, _ = environment.step(np.zeros((2, 3)))

    assert calls
    assert np.array_equal(observation[:, 6:9], next_observation[:, 6:9])


@pytest.mark.skipif(not PVS_AVAILABLE, reason='PVS is optional')
def test_pvs_wave_and_usbl_path_replays_one_seed():
    """The optional real lower layer should replay one seeded episode."""
    scenario = DataCollectionScenario(
        sensor_count=6,
        max_steps=3,
        seed=5,
    )
    config = DataCollectionExecutionConfig(
        mode='pvs_remus100',
        pvs_step_s=0.05,
        wave_amplitude=0.1,
        wave_resolution_m=5.0,
        use_usbl=True,
    )
    executor, observer = build_execution_components(
        scenario,
        config,
        seed=5,
    )
    environment = CooperativeDataCollectionEnv(
        scenario,
        reference_executor=executor,
        position_observer=observer,
    )
    actions = np.zeros((scenario.vehicle_count, 3))
    first_observation, first_info = environment.reset(seed=5)
    first_step = environment.step(actions)
    second_observation, second_info = environment.reset(seed=5)
    second_step = environment.step(actions)

    assert np.allclose(first_observation, second_observation)
    assert np.allclose(first_step[0], second_step[0])
    assert np.allclose(
        first_info['observed_positions_m'],
        second_info['observed_positions_m'],
    )
    assert np.all(np.isfinite(first_step[0]))
