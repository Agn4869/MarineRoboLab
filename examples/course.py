"""Edit the two PID gains and run python examples/course.py."""
from _checkout import activate

activate()
from mini_asv_task import plot, run

if __name__ == "__main__":
    results = {f"PID kp={kp}": run(kp=kp) for kp in (38, 25)}
    for name, result in results.items():
        print(name, "RMSE (m)", round(result.rmse, 4),
              "rudder variation (rad)", round(result.metrics["command_variation"], 3))
    plot(results, "runs/course.png")
