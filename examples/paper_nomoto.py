"""Check Xu et al. (2021), Eq. (20), then switch plants under the same PID."""
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from _checkout import activate

activate()
from marinerobolab.tasks.asv.path_following import Nomoto, plot, run
from marinerobolab.tasks.asv.path_following.course import DT, MiniASVCommand


def check_step(model, out):
    command = MiniASVCommand(.2, 10)
    t = np.arange(round(20 / DT) + 1) * DT
    rate = np.zeros_like(t)
    for i, r in enumerate(rate[:-1]):
        rate[i + 1] = r + DT * model.acceleration([2., 0., r], command)[2]
    exact = (model.K * command.rudder_angle_rad + model.bias) * (1 - np.exp(-t / model.T))
    error = rate - exact
    print(f"Max yaw rate error: {abs(error).max():.6g} rad/s")
    fig, (top, bottom) = plt.subplots(2, 1, sharex=True, figsize=(8, 5), layout="constrained")
    top.plot(t, exact, color="#117b78", label="Exact")
    top.plot(t[::5], rate[::5], "o", ms=4, mfc="none", color="#db692d", label="Euler")
    top.set(ylabel="Yaw rate (rad/s)", title="Nomoto step   /   0.2 rad rudder, no disturbance")
    top.legend(frameon=False)
    bottom.plot(t, error * 1000, color="#4661bd")
    bottom.set(xlabel="Time (s)", ylabel="Euler − exact (mrad/s)")
    for axis in (top, bottom):
        axis.grid(alpha=.2)
        axis.spines[["top", "right"]].set_visible(False)
    fig.savefig(out / "step.png", dpi=145)
    plt.close(fig)


if __name__ == "__main__":
    out = Path("runs/nomoto")
    out.mkdir(parents=True, exist_ok=True)
    model = Nomoto(K=.105, T=4.)  # Illustrative values, not identified in Eq. (20).
    check_step(model, out)
    results = {"MiniASV 3DOF": run("PID"), "Nomoto": run("PID", model=model)}
    for name, trial in results.items():
        print(f"{name}: east RMSE {trial.rmse:.4f} m, north {trial.rows[-1]['north_m']:.2f} m")
    plot(results, out / "course.png")
