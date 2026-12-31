"""Fixed-speed-command MiniASV course, shared by training and evaluation."""
import numpy as np

from marinerobolab import Feedback
from simulation.core.simulator_3dof import pose_derivative_ned
from simulation.dynamics.mini_asv_3dof import MiniASV3DOF, MiniASVCommand

DT, RPM, LIMIT, SLEW = .1, 10., .35, .035
STEPS = 900
MODEL = MiniASV3DOF()


def acceleration(model, velocity, command):
    """Evaluate a stateless model without aliasing its inputs or output."""
    if model is MODEL:
        return MODEL.acceleration(velocity, command)
    acc = np.array(model.acceleration(velocity.copy(), command), dtype=float, copy=True)
    if acc.shape != (3,) or not np.isfinite(acc).all():
        raise ValueError("Expected finite acceleration [du, dv, dr]")
    return acc


def route(north):
    return 5 * (1 - np.cos(north / 35))


def limited(request, last):
    return np.clip(request, max(-LIMIT, last - SLEW), min(LIMIT, last + SLEW))


class Course:
    def __init__(self, seed, *, model=MODEL, sea=None):
        self.model = model
        self.seed = seed
        self.sea = sea

    def reset(self):
        self.velocity = np.array([2., 0., 0.])
        self.pose = np.zeros(3)
        self.last = self.i = 0
        rng = np.random.default_rng(self.seed)
        t = DT * np.arange(STEPS)
        self.noise = (.001 * np.sin(.2 * t + rng.uniform(0, 2*np.pi))
                      + rng.normal(0, .0004, STEPS))
        # Omitted sea preserves the historical benchmark, explicit sea replaces its noise.
        self.field = None if self.sea is None else self.sea.realize(self.seed)
        if self.field is not None:
            self.noise.fill(0.)
        self.rows = []
        return self.feedback()

    def feedback(self):
        n, e, psi = self.pose
        u, v, r = self.velocity
        target = route(n)
        heading = np.arctan2(route(n + 14) - e, 14) - np.arctan2(v, u)
        angle = heading - psi
        rate = np.clip(np.arctan2(np.sin(angle), np.cos(angle)) / 4, -.035, .035)
        signals = dict(north=n, heading=psi, surge=u, sway=v, rate=r,
                       target_rate=rate, rudder=self.last)
        obs = np.array([(rate-r)/.035, r/.035, v/.2, self.last/LIMIT])
        return Feedback(target, e, signals, observation=obs)

    def step(self, command):
        if abs(command - limited(command, self.last)) > 1e-10:
            raise ValueError("Rudder outside shared actuator limits")
        f = self.feedback()
        disturbance = self.noise[self.i]
        acc = acceleration(self.model, self.velocity, MiniASVCommand(command, RPM))
        acc[2] += disturbance
        derivative = pose_derivative_ned(self.pose, self.velocity)
        inputs = {}
        if self.field is not None:
            height, wave = self.field.sample(self.i * DT, self.pose)
            drift = self.field.current.velocity_ned()
            derivative[:2] += drift[:2]
            acc += wave.vector_frd()
            inputs = dict(input_time_s=self.i*DT, wave_height_m=height,
                          current_n_m_s=drift[0], current_e_m_s=drift[1],
                          wave_du_m_s2=wave.surge_m_s2, wave_dv_m_s2=wave.sway_m_s2,
                          wave_dr_rad_s2=wave.yaw_rad_s2)
        self.pose += DT * derivative
        self.velocity += DT * acc
        self.last = command
        self.i += 1
        result = self.feedback()
        self.rows.append(dict(time_s=self.i*DT, north_m=self.pose[0], east_m=self.pose[1],
                              reference_east_m=result.reference, error_m=result.error,
                              rudder_rad=command, yaw_accel_noise=disturbance,
                              requested_rate=f.signals["target_rate"], rate=self.velocity[2], **inputs))
        return result


class CourseEnv:
    """Normalized rudder environment shared by the task registry and TD3."""

    def __init__(self, seed=42, *, model=MODEL, sea=None):
        self.plant = Course(seed, model=model, sea=sea)
        self.obs = None

    def reset(self):
        self.obs = self.plant.reset().observation
        return self.obs.copy(), {}

    def step(self, action):
        if self.obs is None:
            raise RuntimeError("Reset before stepping a new episode")
        if not np.isscalar(action) or not -1 <= action <= 1:
            raise ValueError("Expected one normalized rudder action in [-1, 1]")
        rudder = limited(LIMIT * action, self.plant.last)
        feedback = self.plant.step(rudder)
        nxt = feedback.observation
        reward = -abs(nxt[0]) - .02 * abs(action - self.obs[3])
        truncated = self.plant.i == STEPS
        self.obs = None if truncated else nxt
        return nxt.copy(), float(reward), False, truncated, dict(self.plant.rows[-1])
