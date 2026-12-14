"""A single-episode runner for scalar environments and user-defined policies."""
from dataclasses import dataclass
from math import isfinite
from typing import Callable

from .registry import Environment


@dataclass(frozen=True)
class Episode:
    steps: int
    total_reward: float
    terminated: bool
    truncated: bool
    info: dict


def rollout(env: Environment, policy: Callable, *, max_steps: int) -> Episode:
    """End at the first terminal state, environment timeout or caller limit."""
    if max_steps < 1:
        raise ValueError("max_steps must be positive")
    observation, _ = env.reset()
    total = 0.0
    for step in range(1, max_steps + 1):
        observation, reward, terminal, timeout, info = env.step(policy(observation))
        total += float(reward)
        if not isfinite(total):
            raise ValueError(f"Non-finite reward at step {step}")
        if terminal or timeout:
            return Episode(step, total, bool(terminal), bool(timeout), info)
    return Episode(max_steps, total, False, True, info)
