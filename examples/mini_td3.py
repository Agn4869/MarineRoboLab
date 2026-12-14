"""Optional CPU training. Only evaluation uses seeds 42, 43 and 44."""
import numpy as np
from mini_course import Course, LIMIT, STEPS, limited
from marine_rl.algorithms.td3 import ReplayBuffer, TD3Agent, TD3Config


def train(episodes=16):
    rng = np.random.default_rng(7)
    config = TD3Config(hidden_sizes=(64, 64), discount=.96, tau=.01)
    agent = TD3Agent(4, 1, config, device="cpu", seed=7)
    buffer = ReplayBuffer(4, 1, config.replay_capacity)
    for episode in range(episodes):
        plant = Course(1000 + episode)
        obs = plant.reset().observation
        for i in range(STEPS):
            action = agent.act(obs, noise_std=.18, rng=rng)
            rudder = limited(LIMIT * action[0], plant.last)
            nxt = plant.step(rudder).observation
            reward = -abs(nxt[0]) - .02 * abs(action[0] - obs[3])
            buffer.add(obs, action, reward, nxt, False)  # time cutoff, not terminal
            obs = nxt
            agent.environment_steps += 1
            if len(buffer) >= 256:
                agent.update(buffer, rng=rng)
    return agent
