"""Yaw-rate controllers using the same measured state and actuator."""
import numpy as np

from mini_course import LIMIT, MODEL, RPM, SLEW, MiniASVCommand, limited
from simulation.control.pid import PIDController


class Rudder:
    def __init__(self, method):
        self.method = method

    def reset(self, initial):
        self.method.reset()

    def update(self, feedback, dt):
        s = feedback.signals
        return limited(self.method.update(s, dt), s["rudder"])


class RatePID:
    def __init__(self):
        self.pid = PIDController(38, 3, 1, (-LIMIT, LIMIT), (-.02, .02))

    def reset(self):
        self.pid.reset()

    def update(self, s, dt):
        return self.pid.update(s["target_rate"] - s["rate"], dt)


class RateADRC:
    """First-order linear ADRC with a two-state extended state observer."""
    def reset(self):
        self.rate = self.disturbance = 0.

    def update(self, s, dt):
        b = MODEL.coefficients.a_35 * RPM**2
        bandwidth = 4.
        residual = s["rate"] - self.rate
        self.rate += dt * (self.disturbance + b*s["rudder"] + 2*bandwidth*residual)
        self.disturbance += dt * bandwidth**2 * residual
        return (1.1*(s["target_rate"] - self.rate) - self.disturbance) / b


class Shooting:
    """Evaluate constant rudder sequences with physical or recurrent prediction."""
    def __init__(self, predictor=None):
        self.predictor = predictor

    def reset(self):
        if self.predictor is not None:
            import mini_prediction as mp
            self.past = np.zeros((mp.WINDOW-1, 3))

    def update(self, s, dt):
        choices = np.clip(s["rudder"] + np.linspace(-SLEW, SLEW, 11), -LIMIT, LIMIT)
        horizon = 5
        if self.predictor is None:
            rates = []
            for delta in choices:
                velocity = np.array([s["surge"], s["sway"], s["rate"]])
                cmd = MiniASVCommand(delta, RPM)
                for _ in range(horizon):
                    velocity += dt * MODEL.acceleration(velocity, cmd)
                rates.append(velocity[2])
            rates = np.array(rates)
        else:
            import mini_prediction as mp
            state = np.array([s["sway"], s["rate"]])
            cmds = np.column_stack([choices, np.full(len(choices), RPM)])
            rates = mp.forecast(self.predictor, np.tile(self.past, (len(cmds), 1, 1)),
                                np.tile(state, (len(cmds), 1)),
                                np.repeat(cmds[:, None], horizon, axis=1))[:, 1]
        cost = (rates-s["target_rate"])**2 + .0002*(choices-s["rudder"])**2
        best = choices[cost.argmin()]
        if self.predictor is not None:
            self.past = np.vstack([self.past[1:], mp.features(state, np.array([best, RPM]))])
        return best
