# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Framework-neutral PPO hyperparameter contract."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class PPOConfig:
    """Store a compact set of settings used by a PPO trainer."""

    learning_rate: float = 3.0e-4
    discount: float = 0.99
    gae_lambda: float = 0.95
    clip_ratio: float = 0.20
    update_epochs: int = 10
    batch_size: int = 64
    entropy_weight: float = 0.0
    value_weight: float = 0.5
    maximum_gradient_norm: float = 0.5
    hidden_sizes: tuple = (64, 64)

    def __post_init__(self):
        """Validate probabilities and positive optimizer settings."""
        values = (
            self.learning_rate,
            self.discount,
            self.gae_lambda,
            self.clip_ratio,
            self.entropy_weight,
            self.value_weight,
            self.maximum_gradient_norm,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('PPO floating-point settings must be finite')
        if self.learning_rate <= 0.0:
            raise ValueError('learning_rate must be positive')
        if not 0.0 < self.discount <= 1.0:
            raise ValueError('discount must be in (0, 1]')
        if not 0.0 <= self.gae_lambda <= 1.0:
            raise ValueError('gae_lambda must be in [0, 1]')
        if self.clip_ratio <= 0.0:
            raise ValueError('clip_ratio must be positive')
        if self.entropy_weight < 0.0 or self.value_weight < 0.0:
            raise ValueError('loss weights must be non-negative')
        if self.maximum_gradient_norm <= 0.0:
            raise ValueError('maximum_gradient_norm must be positive')
        for name in ('update_epochs', 'batch_size'):
            value = getattr(self, name)
            if not isinstance(value, int) or value <= 0:
                raise ValueError(f'{name} must be a positive integer')
        if not self.hidden_sizes or any(
            not isinstance(size, int) or size <= 0
            for size in self.hidden_sizes
        ):
            raise ValueError('hidden_sizes must contain positive integers')

    @classmethod
    def from_mapping(cls, values):
        """Create settings from a JSON-compatible mapping."""
        if not isinstance(values, dict):
            raise TypeError('PPO config values must be a mapping')
        payload = dict(values)
        if 'hidden_sizes' in payload:
            payload['hidden_sizes'] = tuple(payload['hidden_sizes'])
        return cls(**payload)
