import numpy as np
import pytest

from marinerobolab.tasks.asv.path_following import CourseEnv, Nomoto, run
from marinerobolab.tasks.asv.path_following.course import MiniASVCommand


def test_nomoto_step_converges_to_exact_rate_and_heading():
    model = Nomoto(K=.105, T=4, bias=.003)
    command = MiniASVCommand(-.2, 10)
    steady = -.2 * .105 + .003
    initial = .01
    exact = [steady + (initial - steady) * np.exp(-5),
             20 * steady + (initial - steady) * 4 * (1 - np.exp(-5))]
    errors = []
    for dt in (.1, .05):
        r, psi = initial, 0.
        for _ in range(round(20 / dt)):
            psi += dt * r
            r += dt * model.acceleration([2, 0, r], command)[2]
        errors.append(np.abs([r, psi] - np.array(exact)))
    assert np.all(errors[0] < [1.3e-5, 5e-5])
    assert np.all(errors[1] < .52 * errors[0])


@pytest.mark.parametrize("T", [0, -1, np.nan, np.inf])
def test_invalid_time_constant(T):
    with pytest.raises(ValueError):
        Nomoto(K=.105, T=T)


@pytest.mark.parametrize("bad", [[0, 1], [0, np.nan, 0], [[0, 0, 0]]])
def test_model_shape_and_finiteness(bad):
    class Broken:
        def acceleration(self, velocity, command):
            return bad

    env = CourseEnv(model=Broken())
    env.reset()
    with pytest.raises(ValueError, match="acceleration"):
        env.step(.1)


def test_model_used_for_plant_and_mpc_predictions():
    class Fixed:
        calls = 0
        output = np.zeros(3)

        def acceleration(self, velocity, command):
            self.calls += 1
            velocity[:] = 0
            return self.output

    model = Fixed()
    result = run("MPC", model=model, candidates=3, horizon=2)
    assert model.calls == len(result.rows) * (1 + 3 * 2)
    assert result.rows[0]["north_m"] == pytest.approx(.2)
    assert np.all(model.output == 0)
    assert all(row["rudder_rad"] == 0 for row in result.rows)


def test_pid_model_substitution_and_default_isolation():
    baseline = run()
    altered = run(model=Nomoto(K=.105, T=4))
    assert altered.rows != baseline.rows
    assert baseline.rows == run().rows
    env = CourseEnv(model=Nomoto(K=.105, T=4))
    env.reset()
    first = env.step(altered.rows[0]["rudder_rad"] / .35)[-1]
    assert first == altered.rows[0]
