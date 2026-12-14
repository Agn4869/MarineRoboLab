"""A first-order speed response using the existing standalone PID, no Torch/ROS."""
import sys
from pathlib import Path

from marinerobolab import ErrorController, Feedback, run_controller

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "simulation"))
from simulation.control.pid import PIDController

DT = 0.05


class SpeedPlant:
    def reset(self):
        self.speed = 0.0
        return Feedback(reference=1.0, value=self.speed)

    def step(self, command):
        # First-order illustrative plant, time constant 1 s and gain 2.
        self.speed += DT * (2 * command - self.speed)
        return Feedback(reference=1.0, value=self.speed)


if __name__ == "__main__":
    for ki in (0.0, 0.5):
        pid = PIDController(kp=1.0, ki=ki, kd=0.05, output_limits=(0, 1))
        run = run_controller(SpeedPlant(), ErrorController(pid), dt=DT, max_steps=300)
        print(f"ki={ki}, final={run.samples[-1].value:.4f} m/s", run.metrics())
