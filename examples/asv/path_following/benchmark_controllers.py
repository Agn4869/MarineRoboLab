"""Run the MiniASV benchmark example from a source checkout."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from _checkout import activate

activate()
from marinerobolab.tasks.asv.path_following.benchmark import main


if __name__ == "__main__":
    main()
