"""Paired runs, statistics and failure semantics."""
import pytest
import marinerobolab as lab


class Constant:
    def __init__(self, seed):
        self.seed = seed
        self.steps = 0

    def reset(self):
        return lab.Feedback(self.seed, 0)

    def step(self, command):
        self.steps += 1
        return lab.Feedback(self.seed, command)


def test_paired_trials():
    calls = []
    methods = {"zero": lambda: lab.PolicyController(lambda _: 0),
               "two": lambda: lab.PolicyController(lambda _: 2)}
    result = lab.benchmark(Constant, methods, seeds=[1, 3], dt=.5, steps=2,
                           record=lambda n, s, p, r: calls.append((n, s, p.steps)))
    assert calls == [(n, s, 2) for n in methods for s in [1, 3]]
    assert result["ranking"] == ["two", "zero"]
    assert result["methods"]["zero"]["rmse_std"] == 1
    assert result["methods"]["two"]["mean"]["iae"] == 1
    with pytest.raises(ValueError, match="distinct"):
        lab.benchmark(Constant, methods, seeds=[1, 1], dt=.5, steps=2)


def test_no_silent_ranking_of_failures():
    class Broken(Constant):
        def step(self, command):
            return lab.Feedback(0, command, reason="failed")

    with pytest.raises(ValueError, match="failed"):
        lab.benchmark(Broken, {"a": lambda: lab.PolicyController(lambda _: 0)},
                      seeds=[0], dt=.5, steps=10)


@pytest.mark.parametrize("sample", [lab.Sample(.2, 0, 0, 0), lab.Sample(.1, 0, float("nan"), 0)])
def test_external_trace_validation(sample):
    def evaluate(name, seed):
        return None, lab.ControlRun(.1, (sample,), "step_limit")
    with pytest.raises(ValueError, match="time grid"):
        lab.benchmark_runs(evaluate, ["demo"], seeds=[4], dt=.1, steps=1)
