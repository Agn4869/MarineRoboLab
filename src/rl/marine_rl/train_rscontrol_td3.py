# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Train one shared TD3 actor on the ideal AUV-RSControl task."""

import argparse
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path

from marine_rl.algorithms.td3 import ReplayBuffer, TD3Agent, TD3Config
from marine_rl.evaluation.rscontrol_demo import run_demo
from marine_rl.policies.td3 import BatchedTD3Policy
from marine_rl.tasks.cooperative_data_collection.env import (
    CooperativeDataCollectionEnv,
    DataCollectionScenario,
)
from marine_rl.tasks.cooperative_data_collection.execution import (
    build_execution_components,
    DataCollectionExecutionConfig,
)
import numpy as np


@dataclass(frozen=True)
class TD3TrainingConfig:
    """Configure the small task-specific TD3 training loop."""

    episodes: int = 50
    warmup_steps: int = 1000
    updates_per_step: int = 1
    checkpoint_interval: int = 10

    def __post_init__(self):
        """Validate episode, warmup and update counts."""
        for name in ('episodes', 'updates_per_step', 'checkpoint_interval'):
            value = getattr(self, name)
            if not isinstance(value, int) or value <= 0:
                raise ValueError(f'{name} must be a positive integer')
        if not isinstance(self.warmup_steps, int) or self.warmup_steps < 0:
            raise ValueError('warmup_steps must be a non-negative integer')

    @classmethod
    def from_mapping(cls, values):
        """Create training settings from a JSON-compatible mapping."""
        if not isinstance(values, dict):
            raise TypeError('training config values must be a mapping')
        return cls(**values)


def train_data_collection_td3(
    scenario=None,
    algorithm=None,
    training=None,
    *,
    output_dir,
    seed=0,
    device='auto',
    resume=None,
    progress=None,
    environment=None,
):
    """Train shared per-vehicle TD3 and return the agent and summaries."""
    scenario = scenario or DataCollectionScenario()
    algorithm = algorithm or TD3Config()
    training = training or TD3TrainingConfig()
    if not isinstance(scenario, DataCollectionScenario):
        raise TypeError('scenario must be a DataCollectionScenario')
    if not isinstance(algorithm, TD3Config):
        raise TypeError('algorithm must be a TD3Config')
    if not isinstance(training, TD3TrainingConfig):
        raise TypeError('training must be a TD3TrainingConfig')
    if not isinstance(seed, int) or seed < 0:
        raise ValueError('seed must be a non-negative integer')

    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    environment = environment or CooperativeDataCollectionEnv(scenario)
    if not isinstance(environment, CooperativeDataCollectionEnv):
        raise TypeError(
            'environment must be a CooperativeDataCollectionEnv'
        )
    if environment.scenario != scenario:
        raise ValueError('environment scenario does not match training')
    if resume is None:
        agent = TD3Agent(
            environment.observation_size,
            environment.action_size,
            algorithm,
            device=device,
            seed=seed,
        )
    else:
        agent = TD3Agent.load(resume, device=device)
        if agent.state_size != environment.observation_size:
            raise ValueError('checkpoint state size does not match task')
        if agent.action_size != environment.action_size:
            raise ValueError('checkpoint action size does not match task')

    replay = ReplayBuffer(
        environment.observation_size,
        environment.action_size,
        agent.config.replay_capacity,
    )
    rng = np.random.default_rng(seed)
    summaries = []
    best_served_nodes = -1
    for episode_index in range(training.episodes):
        observation, _ = environment.reset(seed=seed + episode_index)
        cumulative_reward = 0.0
        latest_losses = {
            'critic_loss': None,
            'actor_loss': None,
        }
        final_info = None
        for step_index in range(1, scenario.max_steps + 1):
            if agent.environment_steps < training.warmup_steps:
                actions = rng.uniform(
                    -1.0,
                    1.0,
                    size=(scenario.vehicle_count, environment.action_size),
                ).astype(np.float32)
            else:
                actions = np.stack([
                    agent.act(
                        row,
                        noise_std=agent.config.exploration_noise_std,
                        rng=rng,
                    )
                    for row in observation
                ])
            (
                next_observation,
                reward,
                terminated,
                truncated,
                info,
            ) = environment.step(actions)
            done = terminated or truncated
            vehicle_rewards = info['per_vehicle_reward']
            for vehicle_index in range(scenario.vehicle_count):
                replay.add(
                    observation[vehicle_index],
                    actions[vehicle_index],
                    vehicle_rewards[vehicle_index],
                    next_observation[vehicle_index],
                    done,
                )
            observation = next_observation
            cumulative_reward += reward
            agent.environment_steps += 1
            final_info = info
            can_update = (
                agent.environment_steps >= training.warmup_steps
                and len(replay) >= agent.config.batch_size
            )
            if can_update:
                for _ in range(training.updates_per_step):
                    latest_losses = agent.update(replay, rng=rng)
            if done:
                break

        summary = _episode_summary(
            episode_index,
            seed + episode_index,
            step_index,
            cumulative_reward,
            final_info,
            latest_losses,
            agent.environment_steps,
            agent.update_steps,
            len(replay),
        )
        summaries.append(summary)
        if progress is not None:
            progress(summary)
        served_nodes = summary['served_nodes']
        if served_nodes > best_served_nodes:
            best_served_nodes = served_nodes
            agent.save(output_dir / 'best.pt')
        if (episode_index + 1) % training.checkpoint_interval == 0:
            agent.save(
                output_dir / f'episode_{episode_index + 1:04d}.pt'
            )

    agent.save(output_dir / 'latest.pt')
    _write_training_curve(
        output_dir / 'training_curve.jsonl',
        summaries,
    )
    return agent, summaries


def _episode_summary(
    episode_index,
    episode_seed,
    steps,
    cumulative_reward,
    final_info,
    latest_losses,
    environment_steps,
    update_steps,
    replay_size,
):
    if final_info is None or not math.isfinite(cumulative_reward):
        raise RuntimeError('episode did not produce valid diagnostics')
    return {
        'episode': episode_index + 1,
        'seed': episode_seed,
        'steps': steps,
        'environment_steps': environment_steps,
        'update_steps': update_steps,
        'replay_size': replay_size,
        'cumulative_reward': float(cumulative_reward),
        'served_nodes': final_info['served_nodes'],
        'collision_pairs_final': final_info['collision_pairs'],
        'boundary_violation': final_info['boundary_violation'],
        'mean_target_distance_m': final_info['mean_target_distance_m'],
        'critic_loss': latest_losses['critic_loss'],
        'actor_loss': latest_losses['actor_loss'],
    }


def _write_training_curve(path, summaries):
    rows = [
        json.dumps(summary, ensure_ascii=False, sort_keys=True)
        for summary in summaries
    ]
    Path(path).write_text(
        '\n'.join(rows) + ('\n' if rows else ''),
        encoding='utf-8',
    )


def _load_config(path):
    if path is None:
        return (
            DataCollectionScenario(),
            TD3Config(),
            TD3TrainingConfig(),
            DataCollectionExecutionConfig(),
        )
    with Path(path).open(encoding='utf-8') as stream:
        values = json.load(stream)
    return (
        DataCollectionScenario.from_mapping(values.get('scenario', {})),
        TD3Config.from_mapping(values.get('algorithm', {})),
        TD3TrainingConfig.from_mapping(values.get('training', {})),
        DataCollectionExecutionConfig.from_mapping(
            values.get('execution', {})
        ),
    )


def main(argv=None):
    """Train, save checkpoints and run one deterministic evaluation."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', type=Path)
    parser.add_argument('--output', type=Path, default=Path('runs/td3'))
    parser.add_argument('--resume', type=Path)
    parser.add_argument('--episodes', type=int)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--device', default='auto')
    arguments = parser.parse_args(argv)
    scenario, algorithm, training, execution = _load_config(
        arguments.config
    )
    if arguments.episodes is not None:
        training = TD3TrainingConfig(
            episodes=arguments.episodes,
            warmup_steps=training.warmup_steps,
            updates_per_step=training.updates_per_step,
            checkpoint_interval=training.checkpoint_interval,
        )

    def print_progress(summary):
        print(json.dumps(summary, ensure_ascii=False))

    executor, observer = build_execution_components(
        scenario,
        execution,
        seed=arguments.seed,
    )
    environment = CooperativeDataCollectionEnv(
        scenario,
        reference_executor=executor,
        position_observer=observer,
    )
    agent, summaries = train_data_collection_td3(
        scenario,
        algorithm,
        training,
        output_dir=arguments.output,
        seed=arguments.seed,
        device=arguments.device,
        resume=arguments.resume,
        progress=print_progress,
        environment=environment,
    )
    evaluation = run_demo(
        scenario,
        seed=arguments.seed + training.episodes,
        policy=BatchedTD3Policy(agent),
        environment=environment,
    )
    result = {
        'seed': arguments.seed,
        'scenario': asdict(scenario),
        'algorithm': asdict(algorithm),
        'training': asdict(training),
        'execution': asdict(execution),
        'device': str(agent.device),
        'episodes_completed': len(summaries),
        'checkpoint': str(arguments.output / 'latest.pt'),
        'training_curve': str(
            arguments.output / 'training_curve.jsonl'
        ),
        'evaluation': evaluation,
    }
    summary_path = arguments.output / 'summary.json'
    summary_path.write_text(
        json.dumps(result, ensure_ascii=False, indent=2),
        encoding='utf-8',
    )
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
