"""Train once, then compare two planners with identical disturbance seeds."""
from _checkout import activate

activate()
from mini_asv_task import plot, run
from mini_asv_task.methods import Shooting
from mini_asv_task.prediction import train, torch
from mini_asv_task.sequence import SequenceMPC

if __name__ == "__main__":
    torch.set_num_threads(1)
    predictor = train()["lstm"]
    for seed in (42, 43, 44):
        trials = {
            "Constant": run(Shooting, predictor=predictor, seed=seed),
            "Sequence": run(SequenceMPC, predictor=predictor, seed=seed,
                            horizon=5, moves=3, move_weight=.0002, iterations=2),
        }
        for name, trial in trials.items():
            print(seed, name, "RMSE (m)", round(trial.rmse, 5),
                  "variation (rad)", round(trial.metrics["command_variation"], 4))
        if seed == 42:
            plot(trials, "runs/sequence_mpc.png")
