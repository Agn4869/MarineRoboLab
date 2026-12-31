import numpy as np
import pytest

from marinerobolab.tasks.asv.path_following.course import Course, DT, LIMIT, SLEW
from marinerobolab.tasks.asv.path_following.methods import Rudder, RateADRC, RatePID, Shooting
from marinerobolab import run_controller


def test_matching_disturbance_limits_and_score():
    records = []
    for factory in (RatePID, RateADRC, Shooting):
        course = Course(42)
        controller = Rudder(factory())
        run = run_controller(course, controller, dt=DT, max_steps=50)
        records.append(course.rows)
        commands = np.array([0.] + [r.command for r in run.samples])
        assert np.max(abs(commands)) <= LIMIT
        assert np.max(abs(np.diff(commands))) <= SLEW + 1e-12
        errors = np.array([row["error_m"] for row in course.rows])
        assert run.metrics()["rmse"] == pytest.approx(np.sqrt(np.mean(errors**2)))
        assert run_controller(course, controller, dt=DT, max_steps=50) == run
    assert len({tuple(r["yaw_accel_noise"] for r in rows) for rows in records}) == 1


def test_predictor_windows_and_previous_applied_rudder():
    pytest.importorskip("torch")
    batches = []

    def predict(batch):
        batches.append(batch.copy())
        return np.zeros((len(batch), 2))

    run_controller(Course(7), Rudder(Shooting(predict)), dt=DT, max_steps=2)
    assert len(batches) == 10
    assert batches[0].shape == (11, 8, 3)
    np.testing.assert_allclose(batches[5][:, -2], 0, atol=1e-12)


def test_low_pass_uses_actual_rudder():
    pytest.importorskip("torch")
    from marinerobolab.tasks.asv.path_following.smoothing import policy

    class Agent:
        def act(self, obs):
            return [.2]

    first = Course(1).reset()
    assert policy(Agent(), .25).update(first, DT) == pytest.approx(.0175)
    assert policy(Agent(), 1).update(first, DT) == pytest.approx(SLEW)


def test_python_run_matches_paired_benchmark(tmp_path):
    from marinerobolab.tasks.asv.path_following import plot, run
    from marinerobolab.tasks.asv.path_following.config import configure

    results = {}
    methods, _ = configure(overrides=["PID.kp=25", "ADRC.observer_bandwidth=2",
                                      "MPC.horizon=2", "MPC.candidates=3"])
    for name, params in [("PID", {"kp": 25}), ("ADRC", {"observer_bandwidth": 2}),
                         ("MPC", {"horizon": 2, "candidates": 3})]:
        result = run(name, **params)
        plant = Course(42)
        expected = run_controller(plant, methods[name](), dt=DT, max_steps=900)
        assert result.rows == plant.rows
        assert result.metrics == expected.metrics()
        assert result.rmse == expected.metrics()["rmse"]
        results[name] = result
    plot(results, tmp_path / "compare.png")
    assert (tmp_path / "compare.png").is_file()
    with pytest.raises(ValueError, match="seed"):
        plot({"PID": results["PID"], "other": run(seed=43)})


def test_custom_controller_class_and_gains(tmp_path):
    from marinerobolab.tasks.asv.path_following import run

    class Constant:
        def __init__(self, command):
            self.command = command

        def reset(self):
            self.steps = 0

        def update(self, signals, dt):
            self.steps += 1
            return self.command if self.steps == 1 else 0.

    r = run(Constant, command=1.)
    assert r.rows[0]["rudder_rad"] == SLEW
    assert r.rows[1]["rudder_rad"] == 0
    r.plot(tmp_path / "single.png")
    assert (tmp_path / "single.png").is_file()
    with pytest.raises(ValueError, match="finite"):
        run(Constant, command=float("inf"))
    with pytest.raises(ValueError, match="kp_typo"):
        run(kp_typo=1)
