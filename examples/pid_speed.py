"""A first-order speed response using the existing standalone PID, no Torch/ROS."""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from marinerobolab import ErrorController, Feedback, benchmark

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


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kp", type=float, default=1.)
    parser.add_argument("--ki", type=float, nargs="+", default=[0., .5])
    parser.add_argument("--kd", type=float, default=.05)
    args = parser.parse_args(argv)
    methods = {
        f"ki={ki}": lambda ki=ki: ErrorController(
            PIDController(args.kp, ki, args.kd, output_limits=(0, 1)))
        for ki in args.ki
    }

    def display(name, seed, plant, run):
        print(f"{name}, final={run.samples[-1].value:.4f} m/s", run.metrics())

    return benchmark(lambda seed: SpeedPlant(), methods, seeds=[0],
                     dt=DT, steps=300, record=display)


if __name__ == "__main__":
    main()
