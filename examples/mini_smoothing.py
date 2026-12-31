"""Run the MiniASV smoothing example from a source checkout."""
from _checkout import activate

activate()
from marinerobolab.tasks.asv.path_following.smoothing import main


if __name__ == "__main__":
    main()
