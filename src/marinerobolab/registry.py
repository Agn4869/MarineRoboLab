"""Installed plugins are discovered by name and loaded only on selection."""
from dataclasses import dataclass
from importlib.metadata import entry_points
from typing import Any, Callable, Protocol


class Environment(Protocol):
    def reset(self) -> tuple[Any, dict]: ...
    def step(self, action: Any) -> tuple[Any, float, bool, bool, dict]: ...


@dataclass(frozen=True)
class Task:
    make_env: Callable[..., Environment]
    train: Callable[[list[str]], None] | None = None
    play: Callable[[list[str]], None] | None = None

    def __post_init__(self):
        if not callable(self.make_env):
            raise TypeError("make_env must be callable")
        for fn in (self.train, self.play):
            if fn is not None and not callable(fn):
                raise TypeError("train and play must be callable when provided")


_local: dict[str, Task] = {}


def _plugins():
    return entry_points(group="marinerobolab.tasks")


def list_tasks() -> list[str]:
    return sorted(set(_local).union(ep.name for ep in _plugins()))


def register_task(name: str, spec: Task) -> None:
    """Register a task for this process, e.g. in a notebook."""
    if not name or name.strip() != name:
        raise ValueError("Expected a nonempty task ID without surrounding spaces")
    if not isinstance(spec, Task):
        raise TypeError("Expected a marinerobolab.Task")
    if name in list_tasks():
        raise ValueError(f"Duplicate task ID: {name}")
    _local[name] = spec


def task(name: str) -> Task:
    matches = [ep for ep in _plugins() if ep.name == name]
    if len(matches) + int(name in _local) > 1:
        raise ValueError(f"Duplicate task ID: {name}. Check installed plugins.")
    if name in _local:
        return _local[name]
    if not matches:
        raise LookupError(f"Unknown task {name!r}. Run marinerobolab list-envs.")
    spec = matches[0].load()
    if not isinstance(spec, Task):
        raise TypeError(f"{name} must export a marinerobolab.Task")
    return spec


def make(name: str, **kwargs) -> Environment:
    return task(name).make_env(**kwargs)
