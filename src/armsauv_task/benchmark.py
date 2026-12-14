"""Evaluate the original ArmsAUV controllers over paired sensor noise."""
import argparse
import csv
from dataclasses import asdict
import json
import math
from pathlib import Path

from marinerobolab import ControlRun, Sample, benchmark_runs
from simulation.control.adrc_armsauv import ADRCConfigArmsAUV
from simulation.control.command_levels import DepthReference
from simulation.diagnostics.depth_control_armsauv import (
    controllers, depth_control_metrics_armsauv, sensor_model, simulate_depth_controller_armsauv,
)
from simulation.visualization.depth_comparison import plot_trajectories

from . import DT, STEPS, TASK_ID


def as_run(trace):
    samples = tuple(Sample(*row) for row in zip(
        trace.time_s, trace.target_depth_m, trace.depth_m, trace.stern_angle_rad,
        strict=True))
    return ControlRun(DT, samples, "step_limit")


def compare(output, seeds, target, pid, adrc):
    DepthReference(target)
    names = list(controllers(pid, adrc))
    if not seeds or len(set(seeds)) != len(seeds) or min(seeds) < 0:
        raise ValueError("Choose distinct nonnegative seeds")
    output.mkdir(parents=True, exist_ok=True)
    first, diagnostics = [], {name: [] for name in names}

    def evaluate(name, seed):
        trace = simulate_depth_controller_armsauv(
            name, controllers(pid, adrc)[name], target, DT * STEPS, DT, sensor_model(seed))
        return trace, as_run(trace)

    with (output / "trajectory.csv").open("w", newline="", encoding="utf8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["method", "seed", "time_s", "target_depth_m", "depth_m",
                         "pre_step_observed_depth_m", "pitch_rad", "stern_angle_rad"])

        def record(name, seed, trace, run):
            if seed == seeds[0]:
                first.append(trace)
            values = depth_control_metrics_armsauv(trace)
            if math.isnan(values["settling_time_s"]):
                values["settling_time_s"] = None
            diagnostics[name].append(dict(seed=seed, **values))
            writer.writerows((name, seed, row.time, row.reference, row.value, observed,
                              pitch, row.command) for row, observed, pitch in zip(
                                  run.samples, trace.observed_depth_m, trace.pitch_rad,
                                  strict=True))

        report = benchmark_runs(evaluate, names, seeds=seeds, dt=DT, steps=STEPS, record=record)

    report.update(task=TASK_ID, target_depth_m=target, controllers=dict(pid=pid, adrc=asdict(adrc)),
                  diagnostics=diagnostics, settling_tolerance_m=.1)
    (output / "metrics.json").write_text(json.dumps(report, indent=2, allow_nan=False),
                                          encoding="utf8")
    plot_trajectories(first, output / "depth")
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", nargs="+", type=int, default=[7, 8, 9])
    parser.add_argument("--output", type=Path, default=Path("runs/armsauv"))
    parser.add_argument("--target-depth-m", type=float, default=3.)
    parser.add_argument("--pid-kp", type=float, default=.12)
    parser.add_argument("--pid-ki", type=float, default=0.)
    parser.add_argument("--pid-kd", type=float, default=.08)
    parser.add_argument("--pid-filter-n", type=float, default=5.)
    parser.add_argument("--adrc-lookahead", type=float, default=3.)
    args = parser.parse_args(argv)
    if not 0 < args.pid_filter_n * DT <= 1:
        parser.error("Expected 0 < dt * pid-filter-n <= 1")
    try:
        report = compare(args.output, args.seeds, args.target_depth_m,
                         dict(kp=args.pid_kp, ki=args.pid_ki, kd=args.pid_kd,
                              derivative_filter_n=args.pid_filter_n),
                         ADRCConfigArmsAUV(depth_lookahead_m=args.adrc_lookahead))
    except ValueError as error:
        parser.error(str(error))
    for name in report["ranking"]:
        stats = report["methods"][name]["mean"]
        trials = report["diagnostics"][name]
        settled = sum(t["settling_time_s"] is not None for t in trials)
        peak = max(t["overshoot_m"] for t in trials)
        print(f"{name:9} RMSE {stats['rmse']:.4f} m   max overshoot {peak:.3f} m   "
              f"settled {settled}/{len(trials)}   variation {stats['command_variation']:.2f} rad")
