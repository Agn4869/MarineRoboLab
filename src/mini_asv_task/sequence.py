"""Receding-horizon rudder sequences for the MiniASV recurrent predictor."""
import numpy as np

from . import prediction as mp
from .course import DT, LIMIT, RPM, SLEW
from .methods import MPCConfig


def project(plans, previous):
    """Enforce the actuator envelope in time order, starting at measured rudder."""
    out = np.empty_like(plans, dtype=float)
    for i, command in enumerate(plans.T):
        previous = np.clip(command, np.maximum(-LIMIT, previous-SLEW),
                           np.minimum(LIMIT, previous+SLEW))
        out[:, i] = previous
    return out


class SequenceMPC:
    def __init__(self, predictor, *, horizon=5, moves=3, move_weight=.0002, iterations=2):
        self.config = MPCConfig(horizon=horizon, move_weight=move_weight)
        if type(moves) is not int or not 1 <= moves <= horizon:
            raise ValueError("Expected 1 <= moves <= horizon")
        if type(iterations) is not int or iterations < 1:
            raise ValueError("Expected positive integer iterations")
        self.predictor = predictor
        self.moves = moves
        self.iterations = iterations

    def reset(self):
        self.plan = np.zeros(self.moves)
        self.past = np.zeros((mp.WINDOW-1, 3))

    def cost(self, plans, state, target, previous):
        # Hold the final planned command until the prediction horizon.
        rudder = np.pad(plans, ((0, 0), (0, self.config.horizon-self.moves)), mode="edge")
        commands = np.stack((rudder, np.full_like(rudder, RPM)), axis=-1)
        path = mp.forecast(self.predictor, np.tile(self.past, (len(plans), 1, 1)),
                           np.tile(state, (len(plans), 1)), commands, trajectory=True)
        changes = np.diff(plans, axis=1, prepend=previous)
        return (np.mean((path[:, :, 1]-target)**2, axis=1)
                + self.config.move_weight * np.sum(changes**2, axis=1))

    def update(self, s, dt):
        if dt != DT:
            raise ValueError("Predictor requires the MiniASV training interval")
        state = np.array([s["sway"], s["rate"]])
        previous = s["rudder"]
        args = state, s["target_rate"], previous
        plan = project(self.plan[None], previous)[0]
        eps = .001
        offsets = eps * np.eye(self.moves)
        for _ in range(self.iterations):
            # Unconstrained central differences. Only feasible plans compete.
            plus, minus = np.split(self.cost(np.vstack((plan+offsets, plan-offsets)), *args), 2)
            gradient = (plus-minus)/(2*eps)
            step = SLEW * gradient / max(np.max(np.abs(gradient)), 1e-12)
            candidates = project(plan - np.array([0., .0625, .25, 1.])[:, None]*step, previous)
            plan = candidates[self.cost(candidates, *args).argmin()]
        best = plan[0]
        self.plan = np.r_[plan[1:], plan[-1]]
        self.past = np.vstack((self.past[1:], mp.features(state, np.array([best, RPM]))))
        return best
