# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Framework-neutral rollout loop for synchronous marine environments."""


def rollout(environment, policy, *, max_steps=None, reset_options=None):
    """Run one episode and return transition diagnostics as dictionaries."""
    if max_steps is not None and (
        not isinstance(max_steps, int) or max_steps <= 0
    ):
        raise ValueError('max_steps must be a positive integer')
    reset_options = reset_options or {}
    observation, _ = environment.reset(**reset_options)
    rows = []
    step_limit = max_steps or environment.scenario.max_steps
    for step_index in range(1, step_limit + 1):
        action = policy(observation)
        (
            observation,
            reward,
            terminated,
            truncated,
            info,
        ) = environment.step(action)
        row = dict(info)
        row.update({
            'step': step_index,
            'reward': float(reward),
            'terminated': bool(terminated),
            'truncated': bool(truncated),
        })
        rows.append(row)
        if terminated or truncated:
            break
    return rows
