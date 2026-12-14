"""MarineRoboLab public API. Importing the core needs no simulator or ML stack."""

from .managers import EnvCfg, ManagedEnv, RewardTerm, TerminationTerm, Transition
from .registry import Environment, Task, load_env_cfg, list_tasks, make, register_task, task
from .runner import Episode, rollout

__all__ = ["Environment", "Task", "list_tasks", "make", "register_task", "task",
           "Episode", "rollout", "load_env_cfg", "EnvCfg", "ManagedEnv",
           "RewardTerm", "TerminationTerm", "Transition"]
