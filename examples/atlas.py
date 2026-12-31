"""Run one experiment or the complete set. See docs/atlas for method notes."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from matplotlib import pyplot as plt

from _checkout import activate

activate()
from marinerobolab.tasks.asv.path_following import advanced, data_mpc, planning, plot, run
from marinerobolab.tasks.asv.path_following.methods import Shooting

CONTROL = {"Sliding": advanced.Sliding, "Backstepping": advanced.Backstepping,
           "Adaptive": advanced.Adaptive, "ESO": advanced.ESO, "DOB": advanced.DOB,
           "NADRC": advanced.NonlinearADRC, "DeePC": data_mpc.DeePC,
           "Koopman": data_mpc.Koopman, "LSTM-MPC": Shooting}
RL = ("DDPG", "TD3", "SAC", "PPO", "RL-PID", "RL-ADRC", "Residual")
PLANNERS = ("MPPI", "LearnedPath")
SEEDS = (42, 43, 44)


def save(out, name, metrics, rows):
    with (out / f"{name}.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    (out / f"{name}.json").write_text(json.dumps(metrics, indent=2, allow_nan=False)+"\n")


def control(name, out, baseline, reuse):
    params = {}
    if name in RL:
        from marinerobolab.tasks.asv.path_following.policies import ALGORITHMS, Policy, train
        import torch
        torch.set_num_threads(1)
        agent = (ALGORITHMS[name].load(out / name, device="cpu") if reuse
                 else train(name, out))
        cls = Policy
        params = dict(kind=name, agent=agent)
    else:
        cls = CONTROL[name]
        if name == "LSTM-MPC":
            import torch
            from marinerobolab.tasks.asv.path_following import prediction
            torch.set_num_threads(1)
            params["predictor"] = prediction.train()["lstm"]
    trials = [run(cls, seed=seed, **params) for seed in SEEDS]
    plot({"PID": baseline[0], name: trials[0]}, out / f"{name}.png")
    export_runs(name, out, trials)


def export_runs(name, out, trials):
    metrics = {t.seed: t.metrics for t in trials}
    save(out, name, metrics, [dict(seed=t.seed, **row) for t in trials for row in t.rows])
    print(name, "mean RMSE", np.mean([t.rmse for t in trials]), flush=True)


def paths(name, out):
    learned = planning.LearnedPath() if name == "LearnedPath" else None
    metrics, rows = {}, []
    fig, axes = plt.subplots(2, 2, figsize=(11, 5), layout="constrained")
    for i, seed in enumerate(range(500, 520)):
        obs = planning.scene(seed)
        x, y, radius = obs
        path = learned(obs) if learned else planning.mppi(obs, seed+1000)
        metrics[seed] = planning.score(path, obs)
        rows.extend(dict(seed=seed, cx=x, cy=y, radius=radius, x=j, y=v)
                    for j, v in enumerate(path))
        if i < 4:
            ax = axes.flat[i]
            ax.add_patch(plt.Circle((x, y), radius, color="#db692d", alpha=.6))
            ax.axhline(0, color="gray", linestyle="--", lw=.8)
            ax.plot(path, color="#117b78", lw=2)
            ax.plot([0, planning.LENGTH], [0, 0], "ko", ms=4)
            ax.set(aspect="equal", ylim=(-9, 9), xlabel="North (m)", ylabel="East (m)",
                   title=f"{name}   /   {seed}    gap {metrics[seed]['clearance']:.2f} m")
    fig.savefig(out / f"{name}.png", dpi=140)
    plt.close(fig)
    save(out, name, metrics, rows)
    print(name, "success", sum(v["success"] for v in metrics.values()), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    names = [*CONTROL, *RL, *PLANNERS]
    parser.add_argument("method", choices=["all", *names], nargs="?", default="all")
    parser.add_argument("--output", type=Path, default=Path("runs/atlas"))
    parser.add_argument("--reuse", action="store_true", help="load trusted local RL weights")
    args = parser.parse_args()
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    selected = names if args.method == "all" else [args.method]
    if args.method not in PLANNERS:
        baseline = [run(seed=seed) for seed in SEEDS]
        export_runs("PID", out, baseline)
        if args.method == "all":
            for name in ("ADRC", "MPC"):
                export_runs(name, out, [run(name, seed=seed) for seed in SEEDS])
    for name in selected:
        if name in PLANNERS:
            paths(name, out)
        else:
            control(name, out, baseline, args.reuse)


if __name__ == "__main__":
    main()
