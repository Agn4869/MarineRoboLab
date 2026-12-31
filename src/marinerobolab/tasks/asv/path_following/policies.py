"""Optional CPU learning experiments. Keep Gymnasium out of the core task."""
from pathlib import Path

import gymnasium as gym
import numpy as np
from stable_baselines3 import DDPG, PPO, SAC, TD3
from stable_baselines3.common.noise import NormalActionNoise
import torch

from .course import Course, DT, LIMIT, SLEW, STEPS, limited
from .methods import RateADRC, RatePID

ALGORITHMS = {"DDPG": DDPG, "TD3": TD3, "SAC": SAC, "PPO": PPO,
              "RL-PID": PPO, "RL-ADRC": PPO, "Residual": PPO}


def observation(s):
    return np.array([(s["target_rate"] - s["rate"]) / .035, s["rate"] / .035,
                     s["sway"] / .2, s["rudder"] / LIMIT], dtype=np.float32)


class Policy:
    """Use exactly the same action mapping during learning and evaluation."""
    def __init__(self, kind, agent=None):
        self.kind = kind
        self.agent = agent

    def reset(self):
        self.base = RateADRC() if self.kind == "RL-ADRC" else RatePID()
        self.base.reset()

    def command(self, s, a):
        if self.kind == "RL-PID":
            self.base.kp = 38 * (1 + .5 * a)
            self.base.pid.kp = self.base.kp
        elif self.kind == "RL-ADRC":
            self.base.control_bandwidth = 1.1 * (1 + .5 * a)
        elif self.kind == "Residual":
            return self.base.update(s, DT) + .06 * a
        else:
            return LIMIT * a
        return self.base.update(s, DT)

    def update(self, s, dt):
        action, _ = self.agent.predict(observation(s), deterministic=True)
        return self.command(s, float(action[0]))


class TrainingCourse(gym.Env):
    def __init__(self, kind):
        self.action_space = gym.spaces.Box(-1., 1., (1,))
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, (4,))
        self.policy = Policy(kind)
        self.episode = 0

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        if seed is not None:
            self.episode = 0
        self.course = Course(1000 + self.episode)
        self.episode += 1
        self.policy.reset()
        self.s = self.course.reset().signals
        return observation(self.s), {}

    def step(self, action):
        prev = self.s["rudder"]
        rudder = limited(self.policy.command(self.s, float(action[0])), prev)
        feedback = self.course.step(rudder)
        self.s = feedback.signals
        obs = observation(self.s)
        reward = -abs(feedback.error) - abs(obs[0]) - .02 * abs(rudder - prev) / SLEW
        return obs, float(reward), False, self.course.i == STEPS, {}


def train(kind, output, *, seed=7, steps=18000):
    torch.set_num_threads(1)
    cls = ALGORITHMS[kind]
    options = dict(n_steps=450, n_epochs=5, batch_size=90) if cls is PPO else dict(
        buffer_size=steps, learning_starts=900, train_freq=4, gradient_steps=2, batch_size=128)
    if cls in (DDPG, TD3):
        options["action_noise"] = NormalActionNoise(np.zeros(1), .15 * np.ones(1))
    agent = cls("MlpPolicy", TrainingCourse(kind), seed=seed, device="cpu",
                policy_kwargs=dict(net_arch=[64, 64]), learning_rate=.0005, **options)
    agent.learn(steps)
    agent.save(Path(output) / kind)
    return agent
