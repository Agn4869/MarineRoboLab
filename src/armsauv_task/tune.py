"""Reproducible PID grid search on fixed ArmsAUV depth trials."""
import argparse
import csv
from itertools import product
import json
import math
from pathlib import Path
from statistics import fmean

from simulation.control.depth_pid_armsauv import DepthPIDControllerArmsAUV
from simulation.diagnostics.depth_control_armsauv import (
    depth_control_metrics_armsauv, sensor_model, simulate_depth_controller_armsauv,
)
from . import DT, STEPS
from .benchmark import as_run


def simulate(kp, kd, n, seed):
    controller = DepthPIDControllerArmsAUV(kp=kp, kd=kd, derivative_filter_n=n)
    return simulate_depth_controller_armsauv(
        "PID", controller, 3., DT * STEPS, DT, sensor_model(seed))


def score(kp, kd, n, seeds):
    errors, peaks, variations, times = [], [], [], []
    for seed in seeds:
        trace = simulate(kp, kd, n, seed)
        diag = depth_control_metrics_armsauv(trace)
        errors.append(diag["rmse_m"])
        peaks.append(diag["overshoot_m"])
        variations.append(as_run(trace).metrics()["command_variation"])
        times.append(diag["settling_time_s"])
    return dict(kp=kp, kd=kd, derivative_filter_n=n, mean_rmse_m=fmean(errors), max_overshoot_m=max(peaks),
                mean_variation_rad=fmean(variations),
                worst_settling_s=max(times) if all(map(math.isfinite, times)) else None)


def select(rows, max_variation=None):
    """Choose on tuning trials only. A failed constraint never silently falls back."""
    eligible = [r for r in rows if r["max_overshoot_m"] <= .1
                and r["worst_settling_s"] is not None
                and (max_variation is None or r["mean_variation_rad"] <= max_variation)]
    if not eligible:
        raise ValueError("No feasible PID in grid")
    return min(eligible, key=lambda r: r["mean_rmse_m"])


def plot(report, path):
    from matplotlib.figure import Figure

    seed = report["holdout_seeds"][0]
    fig = Figure(figsize=(10, 6), layout="constrained")
    depth, stern = fig.subplots(2, sharex=True)
    depth.axhspan(2.9, 3.1, color="#daf2dd")
    depth.axhline(3., color="#315666", linestyle="--", linewidth=1)
    for label, key, color in (("Default", "baseline_holdout", "#bd5c30"),
                              ("Selected", "selected_holdout", "#007979")):
        row = report[key]
        kp, kd, n = (row[k] for k in ("kp", "kd", "derivative_filter_n"))
        trace = simulate(kp, kd, n, seed)
        depth.plot(trace.time_s, trace.depth_m, color=color, linewidth=2,
                   label=f"{label}   Kp={kp}   Kd={kd}   N={n}")
        stern.plot(trace.time_s, trace.stern_angle_rad, color=color, linewidth=1)
    depth.invert_yaxis()
    depth.legend(frameon=False, fontsize=9, loc="upper right")
    depth.set_ylabel("Depth (m)")
    stern.set(xlabel="Time (s)", ylabel="Stern angle (rad)")
    for axis in (depth, stern):
        axis.grid(alpha=.15)
        axis.spines[["top", "right"]].set_visible(False)
    fig.suptitle(f"ArmsAUV   /   3 m depth step     •     Holdout seed {seed}", weight="bold")
    fig.savefig(path, dpi=150)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("runs/depth-grid"))
    parser.add_argument("--max-variation", type=float, help="mean rudder variation limit (rad)")
    parser.add_argument("--filters", nargs="+", type=float, default=[5.])
    args = parser.parse_args()
    if any(not 0 < n * DT <= 1 for n in args.filters):
        parser.error("Expected 0 < dt * filter <= 1")
    if args.max_variation is not None and not 0 < args.max_variation < math.inf:
        parser.error("Expected a finite positive variation limit")
    tuning, holdout = [20, 21, 22], [81, 82, 83]
    grid = product([.04, .08, .12, .16], [.08, .25, .5, 1., 1.5], args.filters)
    rows = [score(kp, kd, n, tuning) for kp, kd, n in grid]
    try:
        chosen = select(rows, args.max_variation)
    except ValueError as exc:
        parser.error(str(exc))
    report = dict(tuning_seeds=tuning, holdout_seeds=holdout, target_depth_m=3., ki=0.,
                  max_variation_rad=args.max_variation, selected_on_tuning=chosen,
                  baseline_holdout=score(.12, .08, 5., holdout),
                  selected_holdout=score(chosen["kp"], chosen["kd"],
                                         chosen["derivative_filter_n"], holdout))
    args.output.mkdir(parents=True, exist_ok=True)
    with (args.output / "grid.csv").open("w", newline="", encoding="utf8") as out:
        writer = csv.DictWriter(out, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    result = json.dumps(report, indent=2, allow_nan=False)
    (args.output / "selection.json").write_text(result, encoding="utf8")
    plot(report, args.output / "comparison.png")
    print(result)


if __name__ == "__main__":
    main()
