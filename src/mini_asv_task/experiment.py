"""Single-run MiniASV experiments with explicit Python parameters."""
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from marinerobolab import run_controller
from .config import controller_factory
from .course import Course, DT, MODEL, STEPS, route
from .methods import Rudder


@dataclass
class CourseResult:
    name: str
    seed: int
    rows: list[dict]
    metrics: dict

    @property
    def rmse(self):
        """East-position RMSE in metres."""
        return self.metrics["rmse"]

    def plot(self, path=None):
        plot({self.name: self}, path)


def run(controller="PID", *, seed=42, model=MODEL, plant_model=None, sea=None, **params):
    """Override plant_model to test mismatch without changing the MPC predictor."""
    if type(seed) is not int or seed < 0:
        raise ValueError("Expected a non-negative integer seed")
    if isinstance(controller, str):
        factory, _ = controller_factory(controller, params, model=model)
        name, method = controller, factory()
    elif isinstance(controller, type):
        name, method = controller.__name__, Rudder(controller(**params))
    else:
        raise TypeError("Pass a controller name or class")
    plant = Course(seed, model=model if plant_model is None else plant_model, sea=sea)
    trial = run_controller(plant, method, dt=DT, max_steps=STEPS)
    return CourseResult(name, seed, plant.rows, trial.metrics())


def plot(results, path=None):
    """Overlay named runs under identical disturbance seeds."""
    from matplotlib import pyplot as plt

    seeds = {r.seed for r in results.values()}
    if len(seeds) != 1:
        raise ValueError("Expected at least one run and a common seed")
    seed = seeds.pop()
    traces = {name: r.rows for name, r in results.items()}

    fig = plt.figure(figsize=(12, 7), layout="constrained")
    axes = fig.subplot_mosaic([["path", "path"], ["error", "command"]])
    n = np.linspace(0, max(rows[-1]["north_m"] for rows in traces.values()), 400)
    axes["path"].plot(n, route(n), "--", color="#1c303c", label="Reference")
    colors = ["#117b78", "#db692d", "#4661bd", "#a33780", "#967013"]
    for index, (name, rows) in enumerate(traces.items()):
        color = colors[index % len(colors)]
        t = [r["time_s"] for r in rows]
        axes["path"].plot([r["north_m"] for r in rows], [r["east_m"] for r in rows],
                          label=name, color=color)
        axes["error"].plot(t, [r["error_m"] for r in rows], color=color)
        axes["command"].plot(t, [r["rudder_rad"] for r in rows], color=color)
    axes["path"].set(xlabel="North (m)", ylabel="East (m)")
    axes["path"].legend(ncol=3, frameon=False)
    axes["error"].set(xlabel="Time (s)", ylabel="East error (m)")
    axes["command"].set(xlabel="Time (s)", ylabel="Rudder (rad)")
    for axis in axes.values():
        axis.grid(alpha=.18)
        axis.spines[["top", "right"]].set_visible(False)
    fig.suptitle(f"MiniASV   /   Course tracking     •     Seed {seed}", weight="bold")
    if path is None:
        plt.show()
    else:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(path, dpi=145)
        plt.close(fig)
