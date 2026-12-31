"""Identify a first-order yaw response on open Esso Osaka free-running trials."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np


TRAIN_DATE = "06-Aug-2020"
EVALUATION_DATE = "31-Jul-2020"
COLUMNS = ("t [s]", "r_angvelo [rad/s]", "delta_rudder [rad]")
SAMPLE_PERIOD_S = 0.1


def read_trial(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        if not set(COLUMNS).issubset(reader.fieldnames or ()):
            raise ValueError(f"{path.name}: missing time, yaw rate or rudder column")
        rows = [
            [float(row[key]) for key in COLUMNS]
            for row in reader
            if any(value.strip() for value in row.values() if isinstance(value, str))
        ]
    values = np.asarray(rows, dtype=float)
    if len(values) < 3 or not np.isfinite(values).all():
        raise ValueError(f"{path.name}: expected at least three finite samples")
    time, yaw_rate, rudder = values.T
    if not np.allclose(np.diff(time), SAMPLE_PERIOD_S, rtol=0, atol=1e-7):
        raise ValueError(f"{path.name}: expected contiguous 0.1 s samples")
    return yaw_rate, rudder


def fit(trials):
    inputs = np.concatenate([np.column_stack((rate[:-1], rudder[:-1])) for rate, rudder in trials])
    targets = np.concatenate([rate[1:] for rate, _ in trials])
    coefficients, _, rank, _ = np.linalg.lstsq(inputs, targets, rcond=None)
    decay, gain = (float(value) for value in coefficients)
    if rank < 2 or not 0 < decay < 1:
        raise ValueError("The training data did not identify a stable first-order response")
    return decay, gain


def evaluate(trial, decay, gain):
    rate, rudder = trial
    one_step = decay * rate[:-1] + gain * rudder[:-1]
    rollout = np.empty_like(rate)
    rollout[0] = rate[0]
    for index, angle in enumerate(rudder[:-1], start=1):
        rollout[index] = decay * rollout[index - 1] + gain * angle
    return {
        "samples": len(rate),
        "one_step_rmse_rad_s": float(np.sqrt(np.mean((one_step - rate[1:]) ** 2))),
        "rollout_rmse_rad_s": float(np.sqrt(np.mean((rollout[1:] - rate[1:]) ** 2))),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path, help="Root of the pinned public FRT-DS-ESSO checkout")
    parser.add_argument("--output", type=Path, default=Path("runs/esso_osaka/yaw_response.json"))
    args = parser.parse_args()
    folder = args.dataset / "data" / "random"
    train = sorted(folder.glob(f"random_{TRAIN_DATE}_*.csv"))
    held_out = sorted(folder.glob(f"random_{EVALUATION_DATE}_*.csv"))
    if len(train) != 5 or len(held_out) != 3:
        parser.error("Expected the five training and three evaluation trials from the pinned dataset")
    try:
        decay, gain = fit([read_trial(path) for path in train])
        evaluation = {path.name: evaluate(read_trial(path), decay, gain) for path in held_out}
    except (OSError, ValueError) as error:
        parser.error(str(error))
    result = {
        "sample_period_s": SAMPLE_PERIOD_S,
        "decay": decay,
        "discrete_rudder_gain": gain,
        "time_constant_s": float(-SAMPLE_PERIOD_S / np.log(decay)),
        "steady_state_gain_per_s": gain / (1 - decay),
        "training_trials": [path.name for path in train],
        "evaluation_trials": evaluation,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf8")
    print(f"{len(evaluation)} held-out trials scored in {args.output}")


if __name__ == "__main__":
    main()
