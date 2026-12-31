"""Edit the two PID gains and run python examples/asv/path_following/compare_pid_gains.py."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from _checkout import activate

activate()
from marinerobolab.tasks.asv.path_following import plot, run

if __name__ == "__main__":
    results = {f"PID kp={kp}": run(kp=kp) for kp in (38, 25)}
    for name, result in results.items():
        print(name, "RMSE (m)", round(result.rmse, 4),
              "rudder variation (rad)", round(result.metrics["command_variation"], 3))
    plot(results, "runs/course.png")
