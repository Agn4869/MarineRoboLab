"""Two small data-driven controllers using identical random excitation."""
import numpy as np
from numpy.lib.stride_tricks import sliding_window_view

from .course import DT, LIMIT, MODEL, RPM, SLEW, MiniASVCommand


def collect(seed=17, steps=3000):
    rng = np.random.default_rng(seed)
    u = rng.uniform(-LIMIT, LIMIT, steps)
    u = .45*u + .55*np.repeat(rng.uniform(-LIMIT, LIMIT, (steps+9)//10), 10)[:steps]
    x = np.zeros((steps + 1, 3))
    x[0, 0] = 2
    for i, delta in enumerate(u):
        x[i+1] = x[i] + DT*MODEL.acceleration(x[i], MiniASVCommand(delta, RPM))
    return u, x[:, 1:]


def lift(x):
    v, r = x.T
    return np.column_stack([v, r, v*abs(v), r*abs(r), v*r, np.ones(len(v))])


class Koopman:
    """EDMD with control. Propagate lifted states without relifting each step."""
    def __init__(self, horizon=5, move_weight=.0002, seed=17):
        u, x = collect(seed)
        design = np.column_stack([lift(x[:-1]), np.sin(u)])
        self.matrix = np.linalg.lstsq(design, lift(x[1:]), rcond=None)[0]
        self.horizon = horizon
        self.move_weight = move_weight

    def reset(self):
        pass

    def update(self, s, dt):
        choices = np.clip(s["rudder"] + np.linspace(-SLEW, SLEW, 11), -LIMIT, LIMIT)
        z = lift(np.array([[s["sway"], s["rate"]]]))
        for _ in range(self.horizon):
            z = z @ self.matrix[:-1] + np.sin(choices[:, None])*self.matrix[-1]
        cost = (z[:, 1] - s["target_rate"])**2 + self.move_weight*(choices - s["rudder"])**2
        return choices[cost.argmin()]


class DeePC:
    """Regularized Hankel optimization with soft history and move penalties."""
    def __init__(self, past=6, horizon=5, ridge=.01, move_weight=.15, seed=17):
        u, x = collect(seed)
        self.past = past
        self.horizon = horizon
        U = sliding_window_view(u/LIMIT, past+horizon).T
        Y = sliding_window_view(x[1:, 1]/.035, past+horizon).T
        # Minimize ||A g - b||² + ridge ||g||² via the smaller dual system.
        # The first move is penalized relative to the last applied command.
        future = U[past:]
        moves = np.diff(future, axis=0, prepend=np.zeros_like(future[:1]))
        self.weight = np.sqrt(move_weight)
        A = np.vstack([10*U[:past], 10*Y[:past], Y[past:], self.weight*moves])
        self.first = np.linalg.solve(A @ A.T + ridge*np.eye(len(A)), A @ future[0])

    def reset(self):
        self.inputs = np.zeros(self.past)
        self.outputs = np.zeros(self.past)

    def update(self, s, dt):
        self.inputs = np.roll(self.inputs, -1)
        self.outputs = np.roll(self.outputs, -1)
        self.inputs[-1] = s["rudder"]/LIMIT
        self.outputs[-1] = s["rate"]/.035
        b = np.r_[10*self.inputs, 10*self.outputs, np.full(self.horizon, s["target_rate"]/.035),
                  self.weight*self.inputs[-1], np.zeros(self.horizon-1)]
        return LIMIT * (self.first @ b)
