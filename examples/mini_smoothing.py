"""Run the MiniASV smoothing example from a source checkout."""
from _checkout import activate

activate()
from mini_asv_task.smoothing import main


if __name__ == "__main__":
    main()
