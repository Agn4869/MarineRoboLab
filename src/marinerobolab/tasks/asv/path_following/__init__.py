"""MiniASV course task. Torch is only needed when learning is requested."""
from marinerobolab import Task
from simulation.environment.sea_state import SeaState
from .course import CourseEnv
from .nomoto import Nomoto
from .experiment import plot, run

__all__ = ["SeaState", "TASK_ID", "TASK", "CourseEnv", "Nomoto", "run", "plot"]

TASK_ID = "MiniASV-Course-v0"


def _benchmark(argv):
    from .benchmark import main
    return main(argv)


TASK = Task(CourseEnv, benchmark=_benchmark, description=(
    "MiniASV course | dt=0.1 s, 900 steps | normalized rudder [-1, 1]\n"
    "Observation: normalized rate error, yaw rate, sway, previous rudder.\n"
    "Reward: negative absolute rate error with a command change penalty. "
    "Benchmark: east error (m), rudder (rad)."
))
