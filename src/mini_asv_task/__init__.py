"""Compatibility imports for the MiniASV course package."""
import sys

from marinerobolab.tasks.asv.path_following import CourseEnv, Nomoto, SeaState, TASK, TASK_ID, plot, run
from marinerobolab.tasks.asv import path_following

__all__ = ["SeaState", "TASK_ID", "TASK", "CourseEnv", "Nomoto", "run", "plot"]
__path__ = path_following.__path__
for name, module in tuple(sys.modules.items()):
    if name.startswith(path_following.__name__ + "."):
        sys.modules[__name__ + name[len(path_following.__name__):]] = module
