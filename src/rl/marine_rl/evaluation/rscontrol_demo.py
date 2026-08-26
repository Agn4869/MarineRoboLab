# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Run the minimal cooperative AUV-RSControl data-collection demo."""

import argparse
import json
from pathlib import Path

from marine_rl.evaluation.rollout import rollout
from marine_rl.policies.baselines import CooperativeTargetPolicy
from marine_rl.tasks.cooperative_data_collection.env import (
    CooperativeDataCollectionEnv,
    DataCollectionScenario,
)
from marine_rl.tasks.cooperative_data_collection.execution import (
    build_execution_components,
    DataCollectionExecutionConfig,
)


def run_demo(
    scenario=None,
    *,
    seed=None,
    max_steps=None,
    policy=None,
    environment=None,
):
    """Run one deterministic target-seeking paper baseline."""
    scenario = scenario or DataCollectionScenario()
    environment = environment or CooperativeDataCollectionEnv(scenario)
    if not isinstance(environment, CooperativeDataCollectionEnv):
        raise TypeError(
            'environment must be a CooperativeDataCollectionEnv'
        )
    policy = policy or CooperativeTargetPolicy(
        vehicle_count=scenario.vehicle_count,
        area_x_m=scenario.area_x_m,
        area_y_m=scenario.area_y_m,
        maximum_depth_m=scenario.maximum_depth_m,
        maximum_yaw_rate_rad_s=scenario.maximum_yaw_rate_rad_s,
    )
    reset_options = {} if seed is None else {'seed': seed}
    rows = rollout(
        environment,
        policy,
        max_steps=max_steps,
        reset_options=reset_options,
    )
    final = rows[-1]
    return {
        'steps': len(rows),
        'cumulative_reward': sum(row['reward'] for row in rows),
        'served_nodes': final['served_nodes'],
        'collision_pairs_final': final['collision_pairs'],
        'boundary_violation': final['boundary_violation'],
        'cumulative_energy': final['cumulative_energy'],
        'mean_target_distance_m': final['mean_target_distance_m'],
        'termination_reason': final['termination_reason'],
    }


def main(argv=None):
    """Load an optional config and print one JSON demo summary."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', type=Path)
    parser.add_argument('--seed', type=int)
    parser.add_argument('--steps', type=int)
    parser.add_argument('--checkpoint', type=Path)
    parser.add_argument('--device', default='auto')
    arguments = parser.parse_args(argv)
    scenario = None
    execution = DataCollectionExecutionConfig()
    if arguments.config is not None:
        with arguments.config.open(encoding='utf-8') as stream:
            values = json.load(stream)
        if 'scenario' in values:
            scenario = DataCollectionScenario.from_mapping(
                values.get('scenario', {})
            )
            execution = DataCollectionExecutionConfig.from_mapping(
                values.get('execution', {})
            )
        else:
            scenario = DataCollectionScenario.from_mapping(values)
    policy = None
    if arguments.checkpoint is not None:
        from marine_rl.algorithms.td3 import TD3Agent
        from marine_rl.policies.td3 import BatchedTD3Policy

        policy = BatchedTD3Policy(TD3Agent.load(
            arguments.checkpoint,
            device=arguments.device,
        ))
    scenario = scenario or DataCollectionScenario()
    executor, observer = build_execution_components(
        scenario,
        execution,
        seed=scenario.seed if arguments.seed is None else arguments.seed,
    )
    environment = CooperativeDataCollectionEnv(
        scenario,
        reference_executor=executor,
        position_observer=observer,
    )
    result = run_demo(
        scenario,
        seed=arguments.seed,
        max_steps=arguments.steps,
        policy=policy,
        environment=environment,
    )
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
