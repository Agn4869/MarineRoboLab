"""Public task contract, gain propagation and repeatable experiments."""
import json
from pathlib import Path
import subprocess
import sys

import pytest

import marinerobolab as lab
from marinerobolab.tasks.asv.path_following import TASK, TASK_ID
from marinerobolab.tasks.asv.path_following.config import configure
from marinerobolab.tasks.asv.path_following.course import Course, DT

ROOT = Path(__file__).resolve().parents[1]


def test_task_registration(monkeypatch):
    monkeypatch.setattr(lab.registry, "_local", {})
    monkeypatch.setattr(lab.registry, "_plugins", lambda: [])
    lab.register_task(TASK_ID, TASK)
    env = lab.make(TASK_ID, seed=7)
    obs, _ = env.reset()
    assert obs.shape == (4,)
    with pytest.raises(ValueError):
        env.step(1.1)
    obs, reward, done, timeout, info = env.step(.8)
    assert not done and not timeout and info["rudder_rad"] == pytest.approx(.035)
    assert reward == pytest.approx(-abs(obs[0]) - .016)
    assert lab.rollout(env, lambda obs: 0., max_steps=901).truncated


def test_controller_variants_are_isolated_and_replayable(tmp_path):
    methods, resolved = configure(ROOT / "examples/asv/path_following/controller_variants.json", ["PID-25.kp=23"])
    assert methods["PID-25"]().method.pid.kp == 23
    assert methods["PID"]().method.pid.kp == 38
    assert methods["ADRC-6"]().method.observer_bandwidth == 6
    assert methods["PID"]().method.pid is not methods["PID"]().method.pid
    path = tmp_path / "controllers.json"
    path.write_text(json.dumps(resolved))
    replay, settings = configure(path)
    assert settings == resolved

    def run(factory):
        return lab.run_controller(Course(10), factory(), dt=DT, max_steps=50)

    assert run(methods["PID"]) != run(methods["PID-25"])
    for name in methods:
        assert run(methods[name]) == run(replay[name])


@pytest.mark.parametrize("setting", [
    "PID.ki=-1", "PID.kp=NaN", "PID.typo=1", "PID.kp=true", "ADRC.b0=0",
    "ADRC.observer_bandwidth=20", "MPC.candidates=4", "MPC.horizon=1.5",
    "MPC.move_weight=-1", "unknown.kp=1",
])
def test_invalid_config(setting):
    with pytest.raises(ValueError):
        configure(overrides=[setting])


def test_source_cli(tmp_path):
    command = [sys.executable, str(ROOT / "examples/run_lab.py")]
    demos = subprocess.check_output(command + ["list-demos"], text=True)
    assert "s175_path_following" in demos and "mqtt" not in demos
    result = subprocess.check_output(command + ["demo", "pid_speed", "--ki", ".4"], text=True)
    assert "ki=0.4" in result
    config = tmp_path / "controllers.json"
    config.write_text('{"short": {"type":"MPC", "candidates":3}}')
    subprocess.run(command + ["benchmark", TASK_ID, "--config", str(config),
                              "--seeds", "7", "--set", "short.horizon=1",
                              "--output", str(tmp_path)], check=True)
    report = json.loads((tmp_path / "metrics.json").read_text())
    assert report["controllers"]["short"]["horizon"] == 1
    assert report["ranking"] == ["short"]
    assert len((tmp_path / "trajectory.csv").read_text().splitlines()) == 901
