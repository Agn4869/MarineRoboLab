"""Compare MiniASV controllers over paired disturbances and export a report."""
import argparse
import csv
import json
from pathlib import Path

from .course import Course, DT, LIMIT, RPM, SLEW, STEPS, limited
from .experiment import CourseResult, plot
from .config import configure
from .methods import MPCConfig, Rudder, Shooting
from marinerobolab import PolicyController, benchmark


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("runs/mini"))
    parser.add_argument("--seeds", nargs="+", type=int, default=[42, 43, 44])
    parser.add_argument("--learn", action="store_true", help="train LSTM and TD3 on CPU")
    parser.add_argument("--config", type=Path, help="JSON object of named controller variants")
    parser.add_argument("--set", action="append", default=[], metavar="NAME.PARAM=VALUE",
                        help="repeatable, e.g. PID.kp=25 or MPC.horizon=8")
    args = parser.parse_args(argv)
    try:
        methods, settings = configure(args.config, args.set)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    if len(set(args.seeds)) != len(args.seeds) or min(args.seeds) < 0:
        parser.error("choose distinct non-negative evaluation seeds")
    if args.learn and set(args.seeds).intersection(range(1000, 1016)):
        parser.error("seeds 1000 through 1015 are reserved for TD3 training")
    output = args.output
    output.mkdir(parents=True, exist_ok=True)
    (output / "controllers.json").write_text(json.dumps(settings, indent=2, allow_nan=False))
    if args.learn:
        try:
            import torch
            from . import prediction, td3
        except ModuleNotFoundError as exc:
            if exc.name not in ("torch", "marine_rl"):
                raise
            parser.error("--learn requires PyTorch and the local package ./src/rl")
        torch.set_num_threads(1)
        predictor = prediction.train()["lstm"]
        agent = td3.train()
        agent.save(output / "td3.pt")
        if "MPC" in settings and settings["MPC"]["type"] == "MPC":
            mpc = MPCConfig(**{k: v for k, v in settings["MPC"].items() if k != "type"})
        else:
            mpc = MPCConfig()
        methods["LSTM-MPC"] = lambda: Rudder(Shooting(predictor, config=mpc))
        methods["TD3"] = lambda: PolicyController(
            lambda obs: limited(LIMIT * agent.act(obs)[0], obs[3]*LIMIT))
    traces = {}
    with (output / "trajectory.csv").open("w", newline="") as stream:
        writer = None

        def record(name, seed, plant, run):
            nonlocal writer
            if writer is None:
                writer = csv.DictWriter(stream, fieldnames=["method", "seed", *plant.rows[0]])
                writer.writeheader()
            writer.writerows(dict(method=name, seed=seed, **row) for row in plant.rows)
            if seed == args.seeds[0]:
                traces[name] = CourseResult(name, seed, plant.rows, run.metrics())

        report = benchmark(Course, methods, seeds=args.seeds, dt=DT, steps=STEPS, record=record)
    report.update(controllers=settings, task="MiniASV-Course-v0", rpm=RPM, rudder_limit_rad=LIMIT,
                  max_change_rad_per_step=SLEW, training_seed=7 if args.learn else None)
    if args.learn:
        from dataclasses import asdict
        report["controllers"]["LSTM-MPC"] = {"type": "LSTM-MPC", **asdict(mpc)}
        report["controllers"]["TD3"] = {"type": "TD3", **asdict(agent.config)}
    (output / "metrics.json").write_text(json.dumps(report, indent=2, allow_nan=False))
    plot(traces, output / "course.png")
    for name in report["ranking"]:
        row = report["methods"][name]
        print(f"{name:10} RMSE {row['mean']['rmse']:.4f} ± {row['rmse_std']:.4f} m"
              f"   rudder variation {row['mean']['command_variation']:.3f} rad")


if __name__ == "__main__":
    main()
