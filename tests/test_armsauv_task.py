"""Parity checks against the legacy ArmsAUV loop and paired benchmark."""
import csv
import json
import math

import pytest

import marinerobolab as lab
from marinerobolab.cli import main
from armsauv_task import TASK_ID, TASK, DepthEnv, LIMIT
from armsauv_task.tune import select
from simulation.visualization.depth_comparison import run_comparison


def test_task_and_legacy_parity(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(lab.registry, "_plugins", lambda: [])
    monkeypatch.setattr(lab.registry, "_local", {})
    lab.register_task(TASK_ID, TASK)
    main(["inspect", TASK_ID])
    assert "pitch rate" in capsys.readouterr().out
    main(["benchmark", TASK_ID, "--output", str(tmp_path), "--seeds", "7"])
    report = json.loads((tmp_path / "metrics.json").read_text())
    assert report["diagnostics"]["PID"][0]["settling_time_s"] is None
    assert report["methods"]["PID"]["mean"]["rmse"] == pytest.approx(1.35654947055)
    with (tmp_path / "trajectory.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 4000
    for trace in run_comparison():
        env = lab.make(TASK_ID, seed=7)
        obs, _ = env.reset()
        trial = [r for r in rows if r["method"] == trace.name]
        for i, row in enumerate(trial):
            assert float(row["depth_m"]) == trace.depth_m[i]
            assert float(row["stern_angle_rad"]) == trace.stern_angle_rad[i]
            assert obs[0] == pytest.approx(3 - trace.observed_depth_m[i])
            obs, reward, done, timeout, info = env.step(trace.stern_angle_rad[i] / LIMIT)
            assert info["depth_m"] == pytest.approx(trace.depth_m[i])
            assert reward == pytest.approx(-abs(3 - trace.depth_m[i]))
            assert not done and timeout == (i == 999)
        with pytest.raises(RuntimeError):
            env.step(0)


def test_seed_and_action_limits():
    env = DepthEnv()
    with pytest.raises(RuntimeError):
        env.step(0)
    initial = env.reset()
    for action in (1.1, -2, math.nan):
        with pytest.raises(ValueError):
            env.step(action)
    env.step(.5)
    assert env.reset() == initial


def test_tuning_constraints():
    ok = dict(mean_rmse_m=1., worst_settling_s=20., max_overshoot_m=.08, mean_variation_rad=8.)
    rows = [dict(ok, mean_rmse_m=.8, worst_settling_s=None),
            dict(ok, mean_rmse_m=.7, max_overshoot_m=.2),
            dict(ok, mean_rmse_m=.6, mean_variation_rad=30.), ok]
    assert select(rows, 15) == ok
    with pytest.raises(ValueError, match="No feasible"):
        select(rows, 5)


def test_simple_run(tmp_path):
    from armsauv_task import run

    for original in run_comparison():
        result = run(original.name)
        assert result.depth_m == pytest.approx(original.depth_m)
        assert result.stern_angle_rad == pytest.approx(original.stern_angle_rad)
    tuned = run(kp=.12, kd=.5, derivative_filter_n=1)
    assert tuned.rmse == pytest.approx(1.0938, abs=.0001)
    assert tuned.metrics["overshoot_m"] < .01
    tuned.plot(tmp_path / "depth.png")
    assert (tmp_path / "depth.png").read_bytes().startswith(b"\x89PNG")
    assert len(run("ADRC", depth_lookahead_m=4, duration_s=1).time_s) == 20
    with pytest.raises(ValueError):
        run(duration_s=.001)
    with pytest.raises(TypeError):
        run(kpp=.4)


def test_overlay_same_target(tmp_path):
    from armsauv_task import plot, run
    trials = {"PID": run(), "ADRC": run("ADRC")}
    plot(trials, tmp_path / "compare.png")
    assert (tmp_path / "compare.png").is_file()
    with pytest.raises(ValueError, match="target"):
        plot({**trials, "other": run(target_depth_m=4)})
