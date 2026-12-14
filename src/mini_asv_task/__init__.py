"""MiniASV source task. Torch is only needed when learning is requested."""
from marinerobolab import Task
from .course import CourseEnv

TASK_ID = "MiniASV-Course-v0"


def _benchmark(argv):
    from .benchmark import main
    return main(argv)


TASK = Task(CourseEnv, benchmark=_benchmark)
