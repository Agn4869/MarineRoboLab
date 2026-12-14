"""Scalar tracking experiments. No RL interface, reward or simulator dependency."""
from dataclasses import dataclass, field
from math import isfinite, sqrt
from typing import Any, Callable, Mapping, Protocol


@dataclass(frozen=True)
class Feedback:
    """Measurements at a sampling instant. Fill reason only at the end."""
    reference: float
    value: float
    signals: Mapping[str, float] = field(default_factory=dict)
    reason: str = ""
    observation: Any = None

    @property
    def error(self):
        return self.reference - self.value


class Controller(Protocol):
    def reset(self, initial: Feedback) -> None: ...
    def update(self, feedback: Feedback, dt: float) -> float: ...


class Plant(Protocol):
    def reset(self) -> Feedback: ...
    def step(self, command: float) -> Feedback: ...


@dataclass
class ErrorController:
    """Adapt existing reset() / update(error, dt) controllers, including PID."""
    controller: Any

    def reset(self, initial):
        self.controller.reset()

    def update(self, feedback, dt):
        return self.controller.update(feedback.error, dt)


@dataclass
class PolicyController:
    """Stateless inference on the plant's original observation."""
    policy: Callable

    def reset(self, initial):
        pass

    def update(self, feedback, dt):
        return self.policy(feedback.observation)


@dataclass(frozen=True)
class Sample:
    time: float
    reference: float
    value: float
    command: float


@dataclass(frozen=True)
class ControlRun:
    dt: float
    samples: tuple[Sample, ...]
    reason: str

    def metrics(self, steps=None):
        """Post-step error and command metrics over a chosen prefix."""
        n = len(self.samples) if steps is None else steps
        if not 1 <= n <= len(self.samples):
            raise ValueError("Invalid comparison horizon")
        rows = self.samples[:n]
        errors = [r.reference - r.value for r in rows]
        return {
            "duration_s": n * self.dt,
            "rmse": sqrt(sum(e * e for e in errors) / n),
            "iae": sum(abs(e) for e in errors) * self.dt,
            "command_rms": sqrt(sum(r.command**2 for r in rows) / n),
            "command_variation": sum(abs(b.command - a.command)
                                     for a, b in zip(rows, rows[1:])),
        }


def _check(feedback):
    if not all(isfinite(v) for v in (feedback.reference, feedback.value,
                                     *feedback.signals.values())):
        raise ValueError("Non-finite feedback")


def run_controller(plant: Plant, controller: Controller, *, dt: float,
                   max_steps: int) -> ControlRun:
    """Reset both sides once, then record the response after each fixed step."""
    if not isfinite(dt) or dt <= 0 or not isinstance(max_steps, int) or max_steps < 1:
        raise ValueError("Expected positive dt and integer max_steps")
    feedback = plant.reset()
    _check(feedback)
    if feedback.reason:
        raise ValueError("Plant already finished at reset")
    controller.reset(feedback)
    samples = []
    for i in range(1, max_steps + 1):
        command = float(controller.update(feedback, dt))
        if not isfinite(command):
            raise ValueError(f"Non-finite command at step {i}")
        feedback = plant.step(command)
        _check(feedback)
        samples.append(Sample(i * dt, feedback.reference, feedback.value, command))
        if feedback.reason:
            break
    return ControlRun(dt, tuple(samples), feedback.reason or "step_limit")
