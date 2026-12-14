"""Paired, fixed-duration scalar control experiments. No optional dependencies."""
from statistics import fmean, pstdev

from .control import run_controller


def benchmark(plant_factory, controllers, *, seeds, dt, steps, record=None):
    """Build fresh plants and controllers for each pair. Lower RMSE ranks first.

    plant_factory(seed) owns the reference scenario and disturbance sequence.
    record(name, seed, plant, run) can stream task-specific trajectories.
    Use run_controller directly for tasks with variable termination times.
    """
    seeds = list(seeds)
    if not controllers or not seeds or len(set(seeds)) != len(seeds):
        raise ValueError("Expected controllers and distinct seeds")
    results = {}
    for name, factory in controllers.items():
        trials = []
        for seed in seeds:
            plant = plant_factory(seed)
            run = run_controller(plant, factory(), dt=dt, max_steps=steps)
            if len(run.samples) != steps or run.reason != "step_limit":
                raise ValueError(f"{name} seed {seed} ended at {len(run.samples)}: {run.reason}")
            trials.append(dict(seed=seed, **run.metrics()))
            if record is not None:
                record(name, seed, plant, run)
        means = {k: fmean(row[k] for row in trials) for k in trials[0] if k != "seed"}
        results[name] = dict(mean=means, rmse_std=pstdev(row["rmse"] for row in trials),
                             trials=trials)
    return dict(seeds=seeds, dt=dt, steps=steps, methods=results,
                ranking=sorted(results, key=lambda k: results[k]["mean"]["rmse"]))
