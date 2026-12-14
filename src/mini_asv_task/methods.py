"""Yaw-rate controllers using the same measured state and actuator."""
from dataclasses import dataclass
import math

import numpy as np

from .course import DT, LIMIT, MODEL, RPM, SLEW, MiniASVCommand, acceleration, limited
from simulation.control.pid import PIDController


class Rudder:
    def __init__(self, method):
        self.method = method

    def reset(self, initial):
        self.method.reset()

    def update(self, feedback, dt):
        s = feedback.signals
        command = float(self.method.update(s, dt))
        if not math.isfinite(command):
            raise ValueError("Expected a finite rudder command")
        return limited(command, s["rudder"])


def check_numbers(*values):
    if not all(type(x) in (float, int) and math.isfinite(x) for x in values):
        raise ValueError("Expected finite numeric parameters")


@dataclass
class RatePID:
    kp: float = 38
    ki: float = 3
    kd: float = 1
    integral_limit: float = .02

    def __post_init__(self):
        check_numbers(self.kp, self.ki, self.kd, self.integral_limit)
        self.pid = PIDController(self.kp, self.ki, self.kd, (-LIMIT, LIMIT),
                                 (-self.integral_limit, self.integral_limit))

    def reset(self):
        self.pid.reset()

    def update(self, s, dt):
        return self.pid.update(s["target_rate"] - s["rate"], dt)


@dataclass
class RateADRC:
    """First-order linear ADRC with a two-state extended state observer."""
    observer_bandwidth: float = 4.
    control_bandwidth: float = 1.1
    b0: float = MODEL.coefficients.a_35 * RPM**2

    def __post_init__(self):
        check_numbers(self.observer_bandwidth, self.control_bandwidth, self.b0)
        if not 0 < self.observer_bandwidth * DT < 2:
            raise ValueError("Euler observer requires 0 < observer_bandwidth * dt < 2")
        if self.control_bandwidth <= 0 or self.b0 <= 0:
            raise ValueError("Expected positive control_bandwidth and b0 for MiniASV")

    def reset(self):
        self.rate = self.disturbance = 0.

    def update(self, s, dt):
        b = self.b0
        bandwidth = self.observer_bandwidth
        residual = s["rate"] - self.rate
        self.rate += dt * (self.disturbance + b*s["rudder"] + 2*bandwidth*residual)
        self.disturbance += dt * bandwidth**2 * residual
        return (self.control_bandwidth*(s["target_rate"] - self.rate) - self.disturbance) / b


@dataclass(frozen=True)
class MPCConfig:
    horizon: int = 5
    candidates: int = 11
    move_weight: float = .0002

    def __post_init__(self):
        check_numbers(self.move_weight)
        if type(self.horizon) is not int or self.horizon < 1:
            raise ValueError("Expected positive integer horizon")
        if type(self.candidates) is not int or self.candidates < 3 or self.candidates % 2 == 0:
            raise ValueError("Use an odd number of candidates >= 3 to include zero change")
        if self.move_weight < 0:
            raise ValueError("Expected nonnegative move_weight")


class Shooting:
    """Evaluate constant rudder sequences with physical or recurrent prediction."""
    def __init__(self, predictor=None, *, config=MPCConfig(), model=MODEL):
        self.model = model
        self.config = config
        self.predictor = predictor

    def reset(self):
        if self.predictor is not None:
            from . import prediction as mp
            self.past = np.zeros((mp.WINDOW-1, 3))

    def update(self, s, dt):
        choices = np.clip(s["rudder"] + np.linspace(-SLEW, SLEW, self.config.candidates), -LIMIT, LIMIT)
        horizon = self.config.horizon
        if self.predictor is None:
            rates = []
            for delta in choices:
                velocity = np.array([s["surge"], s["sway"], s["rate"]])
                cmd = MiniASVCommand(delta, RPM)
                for _ in range(horizon):
                    velocity += dt * acceleration(self.model, velocity, cmd)
                rates.append(velocity[2])
            rates = np.array(rates)
        else:
            from . import prediction as mp
            state = np.array([s["sway"], s["rate"]])
            cmds = np.column_stack([choices, np.full(len(choices), RPM)])
            rates = mp.forecast(self.predictor, np.tile(self.past, (len(cmds), 1, 1)),
                                np.tile(state, (len(cmds), 1)),
                                np.repeat(cmds[:, None], horizon, axis=1))[:, 1]
        cost = (rates-s["target_rate"])**2 + self.config.move_weight*(choices-s["rudder"])**2
        best = choices[cost.argmin()]
        if self.predictor is not None:
            self.past = np.vstack([self.past[1:], mp.features(state, np.array([best, RPM]))])
        return best
