import numpy as np
import pytest

from marinerobolab.tasks.asv.path_following import CourseEnv, SeaState, run
from marinerobolab.tasks.asv.path_following.course import Course, DT, MODEL, STEPS


@pytest.mark.parametrize("params", [dict(hs_m=-1), dict(current_m_s=-.1), dict(tp_s=0),
                                    dict(wave_deg=np.nan), dict(gamma=.5), dict(yaw_gain=np.inf)])
def test_invalid(params):
    with pytest.raises(ValueError):
        SeaState(**params)


def test_seed_moment_direction_and_replay():
    sea = SeaState(hs_m=.35, tp_s=5, wave_deg=90)
    field = sea.realize(42)
    assert 4*np.sqrt(np.sum(field.amplitude**2)/2) == pytest.approx(.35)
    assert abs(field.omega[field.amplitude.argmax()]/(2*np.pi)-.2) < .01
    at = [3, 1, 0]
    height, across = field.sample(2, at)
    assert field.sample(2, at) == sea.realize(42).sample(2, at)
    assert height != sea.realize(43).sample(2, at)[0]
    assert height != field.sample(2, [3, 2, 0])[0]
    _, aligned = field.sample(2, [3, 1, np.pi/2])
    assert abs(across.surge_m_s2) < 1e-12
    assert abs(across.yaw_rad_s2) > 1e-10
    assert abs(aligned.yaw_rad_s2) < 1e-12
    with pytest.raises(ValueError):
        field.sample(0, [0, np.nan, 0])


def test_current_is_added_once_in_ned_and_never_to_body_speed():
    states = []
    for sea in (SeaState(), SeaState(current_m_s=.2)):
        plant = Course(42, sea=sea)
        plant.reset()
        for _ in range(20):
            plant.step(0)
        assert plant.rows[0]['yaw_accel_noise'] == plant.rows[0]['wave_dr_rad_s2'] == 0
        states.append(plant)
    np.testing.assert_allclose(states[1].pose - states[0].pose, [0, 20*DT*.2, 0], atol=1e-12)
    np.testing.assert_array_equal(states[0].velocity, states[1].velocity)


def test_environment_and_controller_share_input_and_keep_legacy():
    sea = SeaState(hs_m=.4)
    env = CourseEnv(seed=42, sea=sea)
    env.reset()
    row = env.step(0.)[-1]
    env.reset()
    assert env.step(0.)[-1] == row
    assert row['input_time_s'] == 0 and row['time_s'] == DT
    assert row['wave_dr_rad_s2'] == run('PID', sea=sea).rows[0]['wave_dr_rad_s2']
    legacy = run().rows[0]
    assert 'wave_height_m' not in legacy
    rng = np.random.default_rng(42)
    assert legacy['yaw_accel_noise'] == pytest.approx(
        .001*np.sin(rng.uniform(0, 2*np.pi))+rng.normal(0, .0004))


def test_mpc_receives_nominal_model_only():
    class Counter:
        def __init__(self):
            self.calls = 0

        def acceleration(self, velocity, command):
            self.calls += 1
            return MODEL.acceleration(velocity, command)
    plant, predictor = Counter(), Counter()
    run("MPC", model=predictor, plant_model=plant, sea=SeaState(hs_m=.1),
        candidates=3, horizon=2)
    assert plant.calls == STEPS
    assert predictor.calls == 6*STEPS


def test_published_study_grid():
    import json
    from itertools import product
    from pathlib import Path

    raw = (Path(__file__).resolve().parents[1] / 'site/studies.js').read_text()
    data = json.loads(raw.split('=', 1)[1].strip().rstrip(';'))
    assert data['seeds'] == [42, 43, 44]
    assert len(data['cases']) == 27
    assert {(c['east'], c['height'], c['drag']) for c in data['cases']} == set(
        product([-.18, 0, .18], [0, .35, .7], [.75, 1, 1.25]))
    for c in data['cases']:
        assert [m['method'] for m in c['results']] == ['PID', 'ADRC', 'PID + PPO']
        assert c['group'] in range(3) and len(c['xy']) == 2
        for m in c['results']:
            assert len(m['rmse']) == len(m['tv']) == 3
            assert len(m['error']) == 90
            assert np.isfinite(m['rmse'] + m['tv'] + m['error']).all()
