"""Point paths from (0, 0) to (40, 0) past a single circular obstacle."""
import numpy as np

LENGTH = 40


def scene(seed):
    return np.random.default_rng(seed).uniform([14, -3, 2], [26, 3, 4])


def clearance(y, obstacle):
    """Minimum signed distance over all continuous segments, including endpoints."""
    x, offset, radius = obstacle
    dy = np.diff(y, axis=-1)
    dx = x - np.arange(LENGTH)
    gap = offset - y[..., :-1]
    t = np.clip((dx + gap*dy)/(1 + dy**2), 0, 1)
    return np.hypot(dx-t, gap-t*dy).min(axis=-1) - radius


def score(y, obstacle):
    gap = float(clearance(y, obstacle))
    return dict(clearance=gap, collision=gap <= 0, endpoint=float(abs(y[-1])),
                success=bool(gap > 0 and abs(y[-1]) <= .5),
                length=float(np.hypot(1, np.diff(y)).sum()))


def mppi(obstacle, seed, samples=512, temperature=.35, sigma=.32):
    """Receding horizon MPPI with a shrinking horizon to the fixed goal."""
    rng = np.random.default_rng(seed)
    controls = np.zeros(LENGTH)
    path = [0.]
    for i in range(LENGTH):
        noise = rng.normal(0, sigma, (samples, LENGTH-i))
        moves = np.clip(controls + noise, -1, 1)
        y = path[-1] + moves.cumsum(axis=1)
        x, offset, radius = obstacle
        gap = np.hypot(np.arange(i+1, LENGTH+1)-x, y-offset) - radius
        cost = ((moves**2).sum(axis=1) + 20*y[:, -1]**2
                + 40*(np.maximum(.8-gap, 0)**2).sum(axis=1)
                + temperature * (noise @ controls)/sigma**2)
        weights = np.exp((cost.min()-cost)/temperature)
        controls = np.clip(controls + weights @ noise / weights.sum(), -1, 1)
        path.append(path[-1] + controls[0])
        controls = controls[1:]
    return np.array(path)


def triangle(x, peak):
    t = np.arange(LENGTH+1)
    return np.minimum(t/x, (LENGTH-t)/(LENGTH-x)) * np.asarray(peak)[..., None]


def teacher(obstacle):
    """Search a triangular waypoint family with a 0.75 m clearance margin."""
    peaks = np.linspace(-10, 10, 201)
    paths = triangle(obstacle[0], peaks)
    return peaks[np.argmin(np.where(clearance(paths, obstacle) >= .75, abs(peaks), np.inf))]


class LearnedPath:
    """Kernel ridge imitation of an offline waypoint search."""
    def __init__(self, count=256, ridge=.001):
        obstacles = np.array([scene(i) for i in range(count)])
        targets = np.array([teacher(obs) for obs in obstacles])
        self.points = np.array([self.features(obs) for obs in obstacles])
        kernel = np.array([self.kernel(obs) for obs in obstacles])
        self.weights = np.linalg.solve(kernel + ridge*np.eye(count), targets)

    @staticmethod
    def features(obs):
        x, y, r = obs
        return np.array([x/8, y/2, r/2, np.sign(y)])

    def kernel(self, obs):
        return np.exp(-np.sum((self.features(obs)-self.points)**2, axis=1))

    def __call__(self, obstacle):
        peak = np.clip(self.kernel(obstacle) @ self.weights, -10, 10)
        return triangle(obstacle[0], peak)
