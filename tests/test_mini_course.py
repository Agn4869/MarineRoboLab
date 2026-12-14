import numpy as np
import pytest

from mini_asv_task.course import Course, DT, LIMIT, SLEW
from mini_asv_task.methods import Rudder, RateADRC, RatePID, Shooting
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
    from mini_asv_task.smoothing import policy

    class Agent:
        def act(self, obs):
            return [.2]

    first = Course(1).reset()
    assert policy(Agent(), .25).update(first, DT) == pytest.approx(.0175)
    assert policy(Agent(), 1).update(first, DT) == pytest.approx(SLEW)
