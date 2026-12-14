"""ArmsAUV positive-down depth task, distinct from the external AUV plugin."""
import math

from marinerobolab import Task
from simulation.control.adrc_armsauv import ADRCConfigArmsAUV
from simulation.control.command_levels import DepthReference
from simulation.diagnostics.depth_control_armsauv import (
    make_controller, sensor_model, simulate_depth_controller_armsauv,
)
from simulation.dynamics.armsauv_longitudinal import (
    ArmsAUVCommand, ArmsAUVLongitudinalModel, ArmsAUVLongitudinalState,
)

TASK_ID = "ArmsAUV-Depth-v0"
DT = .05
STEPS = 1000
LIMIT = math.radians(20)


def run(controller="PID", *, target_depth_m=3., duration_s=DT * STEPS,
        dt=DT, seed=7, **params):
    """Run one fresh controller. Pass PID gains or ADRCConfigArmsAUV fields directly."""
    if controller == "PID":
        n = params.get("derivative_filter_n", 5.)
        if n is not None and not 0 < dt * n <= 1:
            raise ValueError("Expected 0 < dt * derivative_filter_n <= 1")
        method = make_controller(controller, pid=params)
    else:
        method = make_controller(controller, adrc=ADRCConfigArmsAUV(**params))
    return simulate_depth_controller_armsauv(
        controller, method, target_depth_m, duration_s, dt, sensor_model(seed))


def plot(results, path=None):
    """Compare named depth runs at the same target."""
    from simulation.visualization.depth_comparison import plot_depth
    plot_depth(results, path)


class DepthEnv:
    """Normalized stern-plane actions. Observations include sensor noise."""

    def __init__(self, seed=7, target_depth_m=3.):
        self.seed = seed
        self.reference = DepthReference(target_depth_m)
        self.model = ArmsAUVLongitudinalModel()
        self.remaining = 0

    def _observe(self):
        sample = self.sensors.sample(self.state)
        return (self.reference.desired_depth_m - sample.depth_m,
                sample.pitch_rad, sample.pitch_rate_rad_s)

    def reset(self):
        self.sensors = sensor_model(self.seed)
        self.state = ArmsAUVLongitudinalState()
        self.remaining = STEPS
        return self._observe(), {}

    def step(self, action):
        if not self.remaining:
            raise RuntimeError("Reset before stepping a new episode")
        if not -1 <= action <= 1:
            raise ValueError("Expected normalized stern angle in [-1, 1]")
        command = ArmsAUVCommand(stern_angle_rad=float(action) * LIMIT)
        self.state = self.model.step(self.state, command, DT)
        self.remaining -= 1
        error = self.reference.desired_depth_m - self.state.depth_m
        info = dict(depth_m=self.state.depth_m, stern_angle_rad=command.stern_angle_rad)
        return self._observe(), -abs(error), False, self.remaining == 0, info


def _benchmark(argv):
    from .benchmark import main
    return main(argv)


TASK = Task(DepthEnv, benchmark=_benchmark, description=(
    "ArmsAUV depth | dt=0.05 s, 1000 steps | stern [-1, 1] maps to +/-20 deg\n"
    "Observation: measured depth error (m), pitch (rad), pitch rate (rad/s).\n"
    "Reward: negative absolute true depth error (m). Benchmark: PID and three ADRC variants."
))
