"""Compare raw and low-pass filtered TD3 on new disturbance seeds."""
import argparse
import json
from pathlib import Path

import torch

from mini_course import Course, DT, LIMIT, STEPS, limited
from mini_methods import RatePID, Rudder
from marine_rl.algorithms.td3 import TD3Agent, TD3Config
from marinerobolab import PolicyController, benchmark


def policy(agent, alpha):
    def command(obs):
        last = obs[3] * LIMIT
        requested = LIMIT * agent.act(obs)[0]
        return limited(last + alpha * (requested - last), last)
    return PolicyController(command)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    torch.set_num_threads(1)
    config = json.loads((args.run / "metrics.json").read_text())
    if config["task"] != "MiniASV-Course-v0" or "TD3" not in config["methods"]:
        parser.error("run mini_benchmark.py --learn first")
    seeds = [45, 46, 47]
    if set(config["seeds"]).intersection(seeds):
        parser.error("holdout seeds already used in the original run")
    saved = torch.load(args.run / "td3.pt", map_location="cpu", weights_only=True)
    if (saved["state_size"], saved["action_size"]) != (4, 1):
        parser.error("expected a MiniASV actor")
    agent = TD3Agent(4, 1, TD3Config.from_mapping(saved["config"]), device="cpu")
    agent.actor.load_state_dict(saved["actor"])
    agent.actor.eval()
    methods = {"PID": lambda: Rudder(RatePID()), "TD3": lambda: policy(agent, 1.),
               "TD3-LP": lambda: policy(agent, DT / (.3 + DT))}
    report = benchmark(Course, methods, seeds=seeds, dt=DT, steps=STEPS)
    report["filter_tau_s"] = .3
    (args.run / "smoothing.json").write_text(json.dumps(report, indent=2, allow_nan=False))
    for name, row in report["methods"].items():
        print(name, row["mean"])


if __name__ == "__main__":
    main()
