# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Minimal TD3 implementation with an optional PyTorch dependency."""

from dataclasses import asdict, dataclass
import math
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class TD3Config:
    """Store the small set of settings used by a TD3 trainer."""

    learning_rate: float = 8.0e-4
    discount: float = 0.995
    tau: float = 0.001
    hidden_sizes: tuple = (128, 128, 128)
    replay_capacity: int = 80000
    batch_size: int = 64
    policy_delay: int = 2
    exploration_noise_std: float = 0.10
    target_noise_std: float = 0.10
    target_noise_clip: float = 0.50

    def __post_init__(self):
        """Validate dimensions, probabilities and positive settings."""
        rates = (
            self.learning_rate,
            self.tau,
            self.exploration_noise_std,
            self.target_noise_std,
            self.target_noise_clip,
        )
        if not all(math.isfinite(float(value)) for value in rates):
            raise ValueError('TD3 floating-point settings must be finite')
        if self.learning_rate <= 0.0:
            raise ValueError('learning_rate must be positive')
        if not 0.0 < self.discount <= 1.0:
            raise ValueError('discount must be in (0, 1]')
        if not 0.0 < self.tau <= 1.0:
            raise ValueError('tau must be in (0, 1]')
        if any(value < 0.0 for value in rates[2:]):
            raise ValueError('TD3 noise settings must be non-negative')
        if not self.hidden_sizes or any(
            not isinstance(size, int) or size <= 0
            for size in self.hidden_sizes
        ):
            raise ValueError('hidden_sizes must contain positive integers')
        for name in ('replay_capacity', 'batch_size', 'policy_delay'):
            value = getattr(self, name)
            if not isinstance(value, int) or value <= 0:
                raise ValueError(f'{name} must be a positive integer')
        if self.batch_size > self.replay_capacity:
            raise ValueError('batch_size exceeds replay_capacity')

    @classmethod
    def from_mapping(cls, values):
        """Create settings from a JSON-compatible mapping."""
        if not isinstance(values, dict):
            raise TypeError('TD3 config values must be a mapping')
        payload = dict(values)
        if 'hidden_sizes' in payload:
            payload['hidden_sizes'] = tuple(payload['hidden_sizes'])
        return cls(**payload)


class ReplayBuffer:
    """Store fixed-width transitions in preallocated NumPy arrays."""

    def __init__(self, state_size, action_size, capacity):
        """Allocate one bounded transition buffer."""
        for name, value in (
            ('state_size', state_size),
            ('action_size', action_size),
            ('capacity', capacity),
        ):
            if not isinstance(value, int) or value <= 0:
                raise ValueError(f'{name} must be a positive integer')
        self.state_size = state_size
        self.action_size = action_size
        self.capacity = capacity
        self._states = np.empty((capacity, state_size), dtype=np.float32)
        self._actions = np.empty(
            (capacity, action_size),
            dtype=np.float32,
        )
        self._rewards = np.empty((capacity, 1), dtype=np.float32)
        self._next_states = np.empty(
            (capacity, state_size),
            dtype=np.float32,
        )
        self._done = np.empty((capacity, 1), dtype=np.float32)
        self._position = 0
        self._size = 0

    def add(self, state, action, reward, next_state, done):
        """Add one validated transition and overwrite the oldest if full."""
        state = _finite_vector(state, self.state_size, 'state')
        action = _finite_vector(action, self.action_size, 'action')
        next_state = _finite_vector(
            next_state,
            self.state_size,
            'next_state',
        )
        reward = float(reward)
        if not math.isfinite(reward):
            raise ValueError('reward must be finite')
        index = self._position
        self._states[index] = state
        self._actions[index] = action
        self._rewards[index, 0] = reward
        self._next_states[index] = next_state
        self._done[index, 0] = float(bool(done))
        self._position = (index + 1) % self.capacity
        self._size = min(self._size + 1, self.capacity)

    def sample(self, batch_size, rng=None):
        """Return one uniformly sampled transition batch."""
        if not isinstance(batch_size, int) or batch_size <= 0:
            raise ValueError('batch_size must be a positive integer')
        if batch_size > self._size:
            raise ValueError('batch_size exceeds stored transitions')
        rng = rng or np.random.default_rng()
        indices = rng.choice(self._size, size=batch_size, replace=False)
        return (
            self._states[indices],
            self._actions[indices],
            self._rewards[indices],
            self._next_states[indices],
            self._done[indices],
        )

    def __len__(self):
        """Return the number of currently stored transitions."""
        return self._size


class TD3Agent:
    """Train and evaluate one continuous-action TD3 policy."""

    def __init__(
        self,
        state_size,
        action_size,
        config=None,
        *,
        device='auto',
        seed=0,
    ):
        """Create actor, twin critics, targets and optimizers lazily."""
        self.config = config or TD3Config()
        if not isinstance(self.config, TD3Config):
            raise TypeError('config must be a TD3Config')
        for name, value in (
            ('state_size', state_size),
            ('action_size', action_size),
            ('seed', seed),
        ):
            minimum = 0 if name == 'seed' else 1
            if not isinstance(value, int) or value < minimum:
                raise ValueError(f'{name} must be an integer >= {minimum}')
        torch = _require_torch()
        actor_type, critic_type = _network_types(torch)
        self._torch = torch
        self.state_size = state_size
        self.action_size = action_size
        self.seed = seed
        self.device = _resolve_device(torch, device)
        torch.manual_seed(seed)
        if torch.cuda.is_available():
            torch.cuda.manual_seed_all(seed)
        self.actor = actor_type(
            state_size,
            action_size,
            self.config.hidden_sizes,
        ).to(self.device)
        self.actor_target = actor_type(
            state_size,
            action_size,
            self.config.hidden_sizes,
        ).to(self.device)
        self.critic = critic_type(
            state_size,
            action_size,
            self.config.hidden_sizes,
        ).to(self.device)
        self.critic_target = critic_type(
            state_size,
            action_size,
            self.config.hidden_sizes,
        ).to(self.device)
        self.actor_target.load_state_dict(self.actor.state_dict())
        self.critic_target.load_state_dict(self.critic.state_dict())
        self.actor_optimizer = torch.optim.Adam(
            self.actor.parameters(),
            lr=self.config.learning_rate,
        )
        self.critic_optimizer = torch.optim.Adam(
            self.critic.parameters(),
            lr=self.config.learning_rate,
        )
        self.update_steps = 0
        self.environment_steps = 0

    def act(self, state, *, noise_std=0.0, rng=None):
        """Return one clipped action, optionally with Gaussian noise."""
        state = _finite_vector(state, self.state_size, 'state')
        noise_std = float(noise_std)
        if not math.isfinite(noise_std) or noise_std < 0.0:
            raise ValueError('noise_std must be finite and non-negative')
        tensor = self._torch.as_tensor(
            state,
            dtype=self._torch.float32,
            device=self.device,
        ).unsqueeze(0)
        with self._torch.no_grad():
            action = self.actor(tensor).cpu().numpy()[0]
        if noise_std:
            rng = rng or np.random.default_rng()
            action = action + rng.normal(
                0.0,
                noise_std,
                size=self.action_size,
            )
        return np.clip(action, -1.0, 1.0).astype(np.float32)

    def update(self, replay_buffer, rng=None):
        """Run one critic update and a delayed actor/target update."""
        if not isinstance(replay_buffer, ReplayBuffer):
            raise TypeError('replay_buffer must be a ReplayBuffer')
        batch = replay_buffer.sample(self.config.batch_size, rng=rng)
        tensors = [
            self._torch.as_tensor(
                values,
                dtype=self._torch.float32,
                device=self.device,
            )
            for values in batch
        ]
        states, actions, rewards, next_states, done = tensors
        with self._torch.no_grad():
            noise = self._torch.randn_like(actions) * (
                self.config.target_noise_std
            )
            noise = noise.clamp(
                -self.config.target_noise_clip,
                self.config.target_noise_clip,
            )
            next_actions = (
                self.actor_target(next_states) + noise
            ).clamp(-1.0, 1.0)
            target_q1, target_q2 = self.critic_target(
                next_states,
                next_actions,
            )
            target_q = rewards + (1.0 - done) * self.config.discount * (
                self._torch.minimum(target_q1, target_q2)
            )

        current_q1, current_q2 = self.critic(states, actions)
        critic_loss = self._torch.nn.functional.mse_loss(
            current_q1,
            target_q,
        ) + self._torch.nn.functional.mse_loss(current_q2, target_q)
        self.critic_optimizer.zero_grad()
        critic_loss.backward()
        self.critic_optimizer.step()

        self.update_steps += 1
        actor_loss_value = None
        if self.update_steps % self.config.policy_delay == 0:
            actor_loss = -self.critic.q1(
                states,
                self.actor(states),
            ).mean()
            self.actor_optimizer.zero_grad()
            actor_loss.backward()
            self.actor_optimizer.step()
            _soft_update(
                self.actor_target,
                self.actor,
                self.config.tau,
            )
            _soft_update(
                self.critic_target,
                self.critic,
                self.config.tau,
            )
            actor_loss_value = float(actor_loss.detach().cpu())
        return {
            'critic_loss': float(critic_loss.detach().cpu()),
            'actor_loss': actor_loss_value,
        }

    def save(self, path):
        """Save networks, optimizers, settings and progress."""
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        self._torch.save({
            'version': 1,
            'state_size': self.state_size,
            'action_size': self.action_size,
            'seed': self.seed,
            'config': asdict(self.config),
            'actor': self.actor.state_dict(),
            'actor_target': self.actor_target.state_dict(),
            'critic': self.critic.state_dict(),
            'critic_target': self.critic_target.state_dict(),
            'actor_optimizer': self.actor_optimizer.state_dict(),
            'critic_optimizer': self.critic_optimizer.state_dict(),
            'update_steps': self.update_steps,
            'environment_steps': self.environment_steps,
        }, path)

    @classmethod
    def load(cls, path, *, device='auto'):
        """Restore a checkpoint onto the requested device."""
        torch = _require_torch()
        checkpoint = torch.load(
            Path(path),
            map_location='cpu',
            weights_only=False,
        )
        if checkpoint.get('version') != 1:
            raise ValueError('unsupported TD3 checkpoint version')
        agent = cls(
            state_size=int(checkpoint['state_size']),
            action_size=int(checkpoint['action_size']),
            config=TD3Config.from_mapping(checkpoint['config']),
            device=device,
            seed=int(checkpoint.get('seed', 0)),
        )
        agent.actor.load_state_dict(checkpoint['actor'])
        agent.actor_target.load_state_dict(checkpoint['actor_target'])
        agent.critic.load_state_dict(checkpoint['critic'])
        agent.critic_target.load_state_dict(checkpoint['critic_target'])
        agent.actor_optimizer.load_state_dict(
            checkpoint['actor_optimizer']
        )
        agent.critic_optimizer.load_state_dict(
            checkpoint['critic_optimizer']
        )
        agent.update_steps = int(checkpoint['update_steps'])
        agent.environment_steps = int(checkpoint['environment_steps'])
        return agent


def _require_torch():
    try:
        import torch
    except ImportError as error:
        raise RuntimeError(
            'TD3 training requires the optional PyTorch dependency'
        ) from error
    return torch


def _resolve_device(torch, device):
    if device == 'auto':
        device = 'cuda' if torch.cuda.is_available() else 'cpu'
    return torch.device(device)


def _network_types(torch):
    class Actor(torch.nn.Module):
        def __init__(self, state_size, action_size, hidden_sizes):
            super().__init__()
            self.network = _mlp(
                torch,
                state_size,
                hidden_sizes,
                action_size,
                output_activation=torch.nn.Tanh,
            )

        def forward(self, state):
            return self.network(state)

    class TwinCritic(torch.nn.Module):
        def __init__(self, state_size, action_size, hidden_sizes):
            super().__init__()
            input_size = state_size + action_size
            self.first = _mlp(torch, input_size, hidden_sizes, 1)
            self.second = _mlp(torch, input_size, hidden_sizes, 1)

        def forward(self, state, action):
            values = torch.cat((state, action), dim=1)
            return self.first(values), self.second(values)

        def q1(self, state, action):
            values = torch.cat((state, action), dim=1)
            return self.first(values)

    return Actor, TwinCritic


def _mlp(
    torch,
    input_size,
    hidden_sizes,
    output_size,
    output_activation=None,
):
    layers = []
    width = input_size
    for hidden_size in hidden_sizes:
        layers.extend((
            torch.nn.Linear(width, hidden_size),
            torch.nn.ReLU(),
        ))
        width = hidden_size
    layers.append(torch.nn.Linear(width, output_size))
    if output_activation is not None:
        layers.append(output_activation())
    return torch.nn.Sequential(*layers)


def _soft_update(target, source, tau):
    for target_parameter, source_parameter in zip(
        target.parameters(),
        source.parameters(),
    ):
        target_parameter.data.mul_(1.0 - tau)
        target_parameter.data.add_(source_parameter.data, alpha=tau)


def _finite_vector(values, size, name):
    values = np.asarray(values, dtype=np.float32).reshape(-1)
    if values.shape != (size,):
        raise ValueError(f'{name} must have shape ({size},)')
    if not np.all(np.isfinite(values)):
        raise ValueError(f'{name} must contain finite values')
    return values
