"""Edit the gains here and run python examples/depth.py."""
from _checkout import activate

activate()
from armsauv_task import run

if __name__ == "__main__":
    result = run(kp=0.12, kd=0.5, derivative_filter_n=1)
    print(f"RMSE: {result.rmse:.4f} m")
    result.plot("runs/depth.png")
