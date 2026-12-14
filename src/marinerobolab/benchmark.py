"""Paired, fixed-duration scalar control experiments. No optional dependencies."""
from math import isclose, isfinite
from statistics import fmean, pstdev

from .control import run_controller


def benchmark(plant_factory, controllers, *, seeds, dt, steps, record=None):
    """Build fresh plants and controllers for each pair. Lower RMSE ranks first.

    plant_factory(seed) owns the reference scenario and disturbance sequence.
    record(name, seed, trace, run) can stream task-specific trajectories.
    Use run_controller directly for tasks with variable termination times.
    """
    def evaluate(name, seed):
        plant = plant_factory(seed)
        run = run_controller(plant, controllers[name](), dt=dt, max_steps=steps)
        return plant, run

    return benchmark_runs(evaluate, controllers, seeds=seeds, dt=dt, steps=steps, record=record)


def benchmark_runs(evaluate, methods, *, seeds, dt, steps, record=None):
    """Score existing simulators without replacing their observation or step logic.

    evaluate(method_name, seed) returns (task_specific_trace, ControlRun).
    Samples contain post-step truth and the actual command, in task units.
    """
    methods = list(methods)
    if not isfinite(dt) or dt <= 0 or type(steps) is not int or steps < 1:
        raise ValueError("Expected positive dt and integer steps")
    if not methods or len(set(methods)) != len(methods):
        raise ValueError("Expected distinct methods")
    seeds = list(seeds)
    if not seeds or len(set(seeds)) != len(seeds):
        raise ValueError("Expected distinct seeds")
    results = {}
    for name in methods:
        trials = []
        for seed in seeds:
            trace, run = evaluate(name, seed)
            if len(run.samples) != steps or run.reason != "step_limit":
                raise ValueError(f"{name} seed {seed} ended at {len(run.samples)}: {run.reason}")
            if run.dt != dt or any(
                not isclose(row.time, i * dt) or not all(map(isfinite, (
                    row.value, row.reference, row.command)))
                for i, row in enumerate(run.samples, 1)
            ):
                raise ValueError(f"{name} seed {seed}: invalid time grid or non-finite sample")
            trials.append(dict(seed=seed, **run.metrics()))
            if record is not None:
                record(name, seed, trace, run)
        means = {k: fmean(row[k] for row in trials) for k in trials[0] if k != "seed"}
        results[name] = dict(mean=means, rmse_std=pstdev(row["rmse"] for row in trials),
                             trials=trials)
    return dict(seeds=seeds, dt=dt, steps=steps, methods=results,
                ranking=sorted(results, key=lambda k: results[k]["mean"]["rmse"]))
