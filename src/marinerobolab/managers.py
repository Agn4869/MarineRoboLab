"""Named, configurable terms for single-environment tasks."""
from copy import deepcopy
from dataclasses import dataclass, field
from math import isfinite
from typing import Any, Callable


@dataclass(frozen=True)
class Transition:
    observation: Any
    info: dict
    action: Any = None
    reward: float = 0.0
    terminated: bool = False
    truncated: bool = False


@dataclass(frozen=True)
class RewardTerm:
    func: Callable[[Transition], float]
    weight: float = 1.0

    def __post_init__(self):
        if not callable(self.func) or not isfinite(self.weight):
            raise ValueError("Reward terms need a callable and a finite weight")


@dataclass(frozen=True)
class TerminationTerm:
    func: Callable[[Transition], bool]
    timeout: bool = False


@dataclass
class EnvCfg:
    """Actions compose in insertion order. The policy group feeds the runner."""
    observations: dict[str, Callable] = field(default_factory=lambda: {
        "policy": lambda step: step.observation,
    })
    actions: dict[str, Callable] = field(default_factory=dict)
    rewards: dict[str, RewardTerm] = field(default_factory=lambda: {
        "native": RewardTerm(lambda step: step.reward),
    })
    terminations: dict[str, TerminationTerm] = field(default_factory=dict)

    def validate(self):
        if "policy" not in self.observations:
            raise ValueError("Missing policy observation group")
        for group in (self.observations, self.actions):
            if not all(callable(fn) for fn in group.values()):
                raise TypeError("Observation and action terms must be callable")
        if not all(isinstance(term, RewardTerm) for term in self.rewards.values()):
            raise TypeError("Expected RewardTerm")
        if not all(isinstance(term, TerminationTerm) and callable(term.func)
                   for term in self.terminations.values()):
            raise TypeError("Expected callable TerminationTerm")


class ManagedEnv:
    """Keep native episode boundaries even when custom stop terms are removed."""

    def __init__(self, backend, cfg: EnvCfg):
        cfg.validate()
        self.backend = backend
        self.cfg = deepcopy(cfg)
        self._done = True
        self._totals = {}

    def _observe(self, step):
        groups = {name: fn(step) for name, fn in self.cfg.observations.items()}
        return groups["policy"], {**step.info, "observations": groups}

    def reset(self, **kwargs):
        self._done = True
        obs, info = self.backend.reset(**kwargs)
        self._totals = dict.fromkeys(self.cfg.rewards, 0.0)
        result = self._observe(Transition(obs, info))
        self._done = False
        return result

    def step(self, action):
        if self._done:
            raise RuntimeError("Call reset() before stepping a new episode")
        for transform in self.cfg.actions.values():
            action = transform(action)
        self._done = True
        obs, reward, terminal, timeout, info = self.backend.step(action)
        step = Transition(obs, info, action, reward, terminal, timeout)
        values = {}
        for name, term in self.cfg.rewards.items():
            value = float(term.func(step)) * term.weight
            if not isfinite(value):
                raise ValueError(f"Non-finite reward term: {name}")
            values[name] = value
            self._totals[name] += value
        stops = {}
        for name, term in self.cfg.terminations.items():
            stops[name] = bool(term.func(step))
            if stops[name]:
                if term.timeout:
                    timeout = True
                else:
                    terminal = True
        obs, info = self._observe(step)
        self._done = bool(terminal or timeout)
        info.update(reward_terms=values, termination_terms=stops)
        if self._done:
            info["episode_rewards"] = self._totals.copy()
        return obs, sum(values.values()), bool(terminal), bool(timeout and not terminal), info
