# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Policy adapters for the optional PyTorch TD3 agent."""

from marine_rl.algorithms.td3 import TD3Agent
import numpy as np


class BatchedTD3Policy:
    """Apply one shared TD3 actor to one or several observation rows."""

    def __init__(self, agent):
        """Store a trained continuous-action agent."""
        if not isinstance(agent, TD3Agent):
            raise TypeError('agent must be a TD3Agent')
        self.agent = agent

    def __call__(self, observation):
        """Return one action row per supplied observation row."""
        values = np.asarray(observation, dtype=float)
        if values.ndim == 1:
            return self.agent.act(values)
        if values.ndim != 2:
            raise ValueError('observation must have one or two dimensions')
        return np.stack([
            self.agent.act(row)
            for row in values
        ])
