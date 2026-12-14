from math import sqrt

import pytest

from marinerobolab import ErrorController, Feedback, PolicyController, run_controller


class Plant:
    def reset(self):
        self.value = 0.0
        return Feedback(1.0, self.value, observation=1.0)

    def step(self, command):
        self.value += command
        return Feedback(1.0, self.value, reason="done" if self.value >= 0.75 else "",
                        observation=1.0 - self.value)


class Proportional:
    def reset(self):
        self.calls = 0

    def update(self, error, dt):
        self.calls += 1
        return error * dt


def test_wrapped_controller_and_policy():
    pid = Proportional()
    runs = [run_controller(Plant(), method, dt=0.5, max_steps=4) for method in
            (ErrorController(pid), ErrorController(pid), PolicyController(lambda x: 0.5*x))]
    assert pid.calls == 2
    assert runs[0] == runs[1] == runs[2]
    assert runs[0].reason == "done"
    assert runs[0].metrics() == pytest.approx({
        "duration_s": 1, "rmse": sqrt(0.15625), "iae": 0.375,
        "command_rms": sqrt(0.15625), "command_variation": 0.25,
    })
    assert runs[0].metrics(1)["command_variation"] == 0
    with pytest.raises(ValueError):
        runs[0].metrics(3)


def test_limit_and_validation():
    method = ErrorController(Proportional())
    assert run_controller(Plant(), method, dt=0.1, max_steps=1).reason == "step_limit"
    with pytest.raises(ValueError, match="positive"):
        run_controller(Plant(), method, dt=0, max_steps=1)
    with pytest.raises(ValueError, match="command"):
        run_controller(Plant(), PolicyController(lambda _: float("nan")), dt=1, max_steps=1)
