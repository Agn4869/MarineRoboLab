"""Offline MiniASV yaw-rate experiment. Requires NumPy and CPU PyTorch."""
import json
import math

import numpy as np
import torch
from torch import nn

from simulation.dynamics.mini_asv_3dof import MiniASV3DOF, MiniASVCommand

DT, WINDOW, HORIZON = 0.1, 8, 5
MODEL = MiniASV3DOF()


def advance(state, command):
    """The MiniASV sway and yaw equations are independent of surge."""
    v, r = state
    delta, rpm = command
    rates = MODEL.acceleration([0., v, r], MiniASVCommand(delta, rpm))
    return np.asarray(state) + DT * rates[1:]


def simulate(seed, steps=600):
    rng = np.random.default_rng(seed)
    states = [np.zeros(2)]
    commands = []
    for i in range(steps):
        if i % 12 == 0:
            cmd = rng.uniform([-.35, 4.], [.35, 16.])
        commands.append(cmd)
        states.append(advance(states[-1], cmd))
    return np.asarray(states), np.asarray(commands)


def features(states, commands):
    force = commands[..., 1]**2 * np.sin(commands[..., 0])
    return np.concatenate([states, force[..., None]], axis=-1)


def train():
    """Split by complete simulations, then form overlapping training windows."""
    sequences, targets = [], []
    for seed in range(8):
        state, cmd = simulate(seed)
        x = features(state[:-1], cmd)
        sequences.extend(x[i-WINDOW:i] for i in range(WINDOW, len(x)+1))
        targets.extend(np.diff(state, axis=0)[WINDOW-1:])
    x, y = np.asarray(sequences), np.asarray(targets)
    scale, out = x.std(axis=(0, 1)), y.std(axis=0)
    X = torch.tensor(x / scale, dtype=torch.float32)
    Y = torch.tensor(y / out, dtype=torch.float32)
    design = np.column_stack([x[:, -1], np.ones(len(x))])
    coeff = np.linalg.lstsq(design, y, rcond=None)[0]
    torch.manual_seed(7)
    recurrent = nn.LSTM(3, 16, batch_first=True)
    head = nn.Linear(16, 2)
    opt = torch.optim.Adam([*recurrent.parameters(), *head.parameters()], lr=.01)
    for _ in range(24):
        for idx in torch.randperm(len(x)).split(128):
            hidden, _ = recurrent(X[idx])
            loss = (head(hidden[:, -1]) - Y[idx]).square().mean()
            opt.zero_grad()
            loss.backward()
            opt.step()

    @torch.no_grad()
    def lstm(batch):
        hidden, _ = recurrent(torch.as_tensor(batch / scale, dtype=torch.float32))
        return head(hidden[:, -1]).numpy() * out

    def linear(batch):
        return batch[:, -1] @ coeff[:-1] + coeff[-1]

    return {"persistence": lambda b: np.zeros((len(b), 2)), "linear": linear, "lstm": lstm}


def forecast(model, past, current, future, *, trajectory=False):
    """Roll forward with known commands only. No future state enters the window."""
    state = current
    path = []
    for command in future.transpose(1, 0, 2):
        window = np.concatenate([past, features(state, command)[:, None, :]], axis=1)
        state = state + model(window)
        if trajectory:
            path.append(state)
        past = window[:, 1:]
    return np.stack(path, axis=1) if trajectory else state


def evaluate(models, states, commands):
    if len(states) != len(commands) + 1 or len(commands) < WINDOW + HORIZON - 1:
        raise ValueError("Expected N commands, N+1 states and a complete forecast window")
    x = features(states[:-1], commands)
    ix = np.arange(WINDOW-1, len(commands)-HORIZON+1)
    past = x[ix[:, None] + np.arange(1-WINDOW, 0)]
    future = commands[ix[:, None] + np.arange(HORIZON)]
    truth = states[ix+HORIZON, 1]
    return {name: float(np.sqrt(np.mean(
        (forecast(fn, past, states[ix], future)[:, 1] - truth)**2
    ))) for name, fn in models.items()}


def closed_loop(model):
    """Choose a bounded constant rudder over the horizon and apply one step."""
    state = np.zeros(2)
    past = np.zeros((WINDOW-1, 3))
    previous = 0.
    errors = []
    for i in range(200):
        target = .015 if i < 100 else -.015
        choices = np.clip(previous + np.linspace(-.035, .035, 11), -.35, .35)
        cmd = np.column_stack([choices, np.full(len(choices), 10.)])
        predicted = forecast(model, np.tile(past, (len(cmd), 1, 1)),
                             np.tile(state, (len(cmd), 1)), np.repeat(cmd[:, None], HORIZON, 1))
        cost = (predicted[:, 1] - target)**2 + .0002 * (choices - previous)**2
        best = cmd[cost.argmin()]
        past = np.vstack([past[1:], features(state, best)])
        state = advance(state, best)
        previous = best[0]
        errors.append(state[1] - target)
    return math.sqrt(np.mean(np.square(errors)))


def main():
    torch.set_num_threads(1)
    models = train()
    print(json.dumps({
        "prediction_rmse_rad_s": evaluate(models, *simulate(42)),
        "tracking_rmse_rad_s": {k: closed_loop(fn) for k, fn in models.items()},
    }, indent=2, allow_nan=False))
