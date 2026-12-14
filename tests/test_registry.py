import sys
from types import SimpleNamespace

import pytest

import marinerobolab as lab
from marinerobolab import registry
from marinerobolab.cli import main


@pytest.fixture(autouse=True)
def isolated(monkeypatch):
    monkeypatch.setattr(registry, "_local", {})
    monkeypatch.setattr(registry, "_plugins", lambda: [])


def test_local_task_and_cli(monkeypatch):
    calls = []
    lab.register_task("demo", lab.Task(dict, train=calls.append))
    assert lab.make("demo", speed=3) == {"speed": 3}
    with pytest.raises(ValueError, match="Duplicate"):
        lab.register_task("demo", lab.Task(dict))
    with pytest.raises(LookupError):
        lab.make("missing")
    before = sys.argv[:]
    main(["train", "demo", "--seed", "12"])
    assert calls == [["--seed", "12"]]
    assert sys.argv == before
    with pytest.raises(SystemExit, match="2"):
        main(["play", "demo"])


def test_lazy_and_ambiguous_plugins(monkeypatch):
    bad = SimpleNamespace(name="bad", load=lambda: pytest.fail("imported unrelated task"))
    good = SimpleNamespace(name="good", load=lambda: lab.Task(dict))
    plugins = [bad, good]
    monkeypatch.setattr(registry, "_plugins", lambda: plugins)
    assert lab.list_tasks() == ["bad", "good"]
    assert lab.make("good") == {}
    with pytest.raises(ValueError):
        lab.register_task("good", lab.Task(dict))
    plugins.append(good)
    with pytest.raises(ValueError, match="Duplicate"):
        lab.make("good")


@pytest.mark.parametrize("limit,steps,terminal", [(1, 1, False), (5, 2, True)])
def test_runner(limit, steps, terminal):
    class Env:
        def reset(self):
            return 0, {}

        def step(self, action):
            return action, action, action == 2, False, {}

    result = lab.rollout(Env(), lambda obs: obs + 1, max_steps=limit)
    assert result == lab.Episode(steps, 3 if terminal else 1, terminal, not terminal, {})
    with pytest.raises(ValueError):
        lab.rollout(Env(), lambda obs: float("nan"), max_steps=1)
