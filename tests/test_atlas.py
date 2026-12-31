"""Regression checks for the optional research experiments."""
import numpy as np
import pytest

from marinerobolab.tasks.asv.path_following import advanced, data_mpc, planning, run
from marinerobolab.tasks.asv.path_following.course import DT, LIMIT, SLEW, Course


@pytest.mark.parametrize("controller", [
    advanced.Sliding, advanced.Backstepping, advanced.Adaptive, advanced.ESO,
    advanced.DOB, advanced.NonlinearADRC, data_mpc.DeePC, data_mpc.Koopman,
])
def test_controller_tracking_and_reset(controller):
    result = run(controller)
    commands = np.array([r["rudder_rad"] for r in result.rows])
    assert len(commands) == 900
    assert result.rmse < 1.
    assert np.max(abs(commands)) <= LIMIT
    assert np.max(abs(np.diff(commands, prepend=0))) <= SLEW + 1e-12
    method = controller()
    state = Course(42).reset().signals
    method.reset()
    first = method.update(state, DT)
    method.update({**state, "rate": .02, "rudder": .1}, DT)
    method.reset()
    assert method.update(state, DT) == pytest.approx(first)


def test_deepc_first_move_matches_direct_primal_solve(monkeypatch):
    u, x = data_mpc.collect(17, 25)
    monkeypatch.setattr(data_mpc, "collect", lambda seed: (u, x))
    method = data_mpc.DeePC(past=1, horizon=2, ridge=.5, move_weight=1.)
    method.reset()
    s = dict(rudder=.02, rate=.003, target_rate=.012)
    U = np.array([u[i:i+3] for i in range(23)]).T / LIMIT
    Y = np.array([x[i+1:i+4, 1] for i in range(23)]).T / .035
    A = np.vstack([10*U[0], 10*Y[0], Y[1:], U[1], U[2]-U[1]])
    b = [10*.02/LIMIT, 10*.003/.035, .012/.035, .012/.035, .02/LIMIT, 0.]
    g = np.linalg.solve(A.T @ A + .5*np.eye(23), A.T @ b)
    assert method.update(s, DT) == pytest.approx(LIMIT*(U[1] @ g))


def test_continuous_collision_and_goal():
    path = np.zeros(41)
    assert planning.score(path, [10.5, 0, .1])["collision"]
    assert planning.score(path, [10, 1, 1])["collision"]
    assert not planning.score(path + 1, [10, 5, 1])["success"]


def test_planners():
    obstacle = planning.scene(500)
    learned = planning.LearnedPath()
    for path in [learned(obstacle), planning.mppi(obstacle, 1500)]:
        assert path[0] == 0 and len(path) == 41
        assert np.max(abs(np.diff(path))) <= 1 + 1e-12
        assert planning.score(path, obstacle)["success"]


@pytest.mark.parametrize("kind", ["DDPG", "TD3", "SAC", "PPO", "RL-PID", "RL-ADRC", "Residual"])
def test_policy_training_matches_evaluation(kind):
    pytest.importorskip("stable_baselines3")
    from marinerobolab.tasks.asv.path_following.policies import Policy, TrainingCourse, observation
    from marinerobolab.tasks.asv.path_following.course import limited

    env = TrainingCourse(kind)
    env.reset(seed=7)
    course = Course(1000)
    s = course.reset().signals
    policy = Policy(kind)
    policy.reset()
    for a in [.3, -.8, .0, .7]*5:
        command = limited(policy.command(s, a), s["rudder"])
        s = course.step(command).signals
        obs, reward, terminal, truncated, _ = env.step([a])
        np.testing.assert_array_equal(obs, observation(s))
        assert np.isfinite(reward) and not terminal and not truncated
