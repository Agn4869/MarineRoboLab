from types import SimpleNamespace

import pytest

import marinerobolab as lab
from marinerobolab import registry
from marinerobolab.cli import main


class Counter:
    def reset(self):
        self.n = 0
        return 0, {}

    def step(self, action):
        self.n += 1
        return self.n, action, False, self.n == 3, {"step": self.n}


def test_named_groups_and_totals():
    cfg = lab.EnvCfg()
    cfg.actions.update(double=lambda x: x * 2, offset=lambda x: x + 1)
    cfg.observations["aux"] = lambda t: -t.observation
    cfg.rewards["cost"] = lab.RewardTerm(lambda t: t.action, -0.5)
    cfg.terminations["goal"] = lab.TerminationTerm(lambda t: t.observation >= 2)
    env = lab.ManagedEnv(Counter(), cfg)
    cfg.actions.clear()
    with pytest.raises(RuntimeError):
        env.step(1)
    for _ in range(2):
        assert env.reset()[1]["observations"]["aux"] == 0
        result = lab.rollout(env, lambda obs: 1, max_steps=5)
        assert result.steps == 2 and result.terminated and not result.truncated
        assert result.total_reward == 3
        assert result.info["observations"]["aux"] == -2
        assert result.info["episode_rewards"] == {"native": 6, "cost": -3}
        with pytest.raises(RuntimeError):
            env.step(1)


def test_native_timeout_and_terminal_priority():
    cfg = lab.EnvCfg()
    env = lab.ManagedEnv(Counter(), cfg)
    assert lab.rollout(env, lambda obs: 1, max_steps=5).truncated
    cfg.terminations["goal"] = lab.TerminationTerm(lambda t: t.observation == 3)
    done = lab.rollout(lab.ManagedEnv(Counter(), cfg), lambda obs: 1, max_steps=5)
    assert done.terminated and not done.truncated
    cfg.terminations["budget"] = lab.TerminationTerm(lambda t: True, timeout=True)
    early = lab.rollout(lab.ManagedEnv(Counter(), cfg), lambda obs: 1, max_steps=5)
    assert early.steps == 1 and early.truncated


def test_inspect_and_config_isolation(monkeypatch, capsys):
    shared = lab.EnvCfg()
    spec = lab.Task(Counter, env_cfg=lambda: shared)
    ep = SimpleNamespace(name="test", load=lambda: spec)
    monkeypatch.setattr(registry, "_plugins", lambda: [ep])
    cfg = lab.load_env_cfg("test")
    cfg.observations.clear()
    with pytest.raises(ValueError, match="policy"):
        lab.make("test", cfg=cfg)
    main(["inspect", "test"])
    assert "observations policy" in capsys.readouterr().out
    with pytest.raises(ValueError, match="native"):
        lab.rollout(lab.make("test"), lambda obs: float("nan"), max_steps=2)
