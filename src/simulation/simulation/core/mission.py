# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Reusable mission completion, timeout and safety termination logic."""

from dataclasses import dataclass
from enum import Enum
import math


class TerminationReason(str, Enum):
    """Describe why a mission stopped."""

    COMPLETED = 'completed'
    TIMEOUT = 'timeout'
    UNSTABLE = 'unstable'
    CANCELLED = 'cancelled'


@dataclass(frozen=True)
class MissionStatus:
    """Store one terminal mission outcome."""

    reason: TerminationReason
    elapsed_time_s: float
    step_count: int


class MissionLifecycle:
    """Evaluate mission terminal conditions without owning the loop."""

    def __init__(self, max_duration_s):
        """Configure the positive mission timeout."""
        if not math.isfinite(float(max_duration_s)):
            raise ValueError('max_duration_s must be finite')
        if max_duration_s <= 0.0:
            raise ValueError('max_duration_s must be positive')
        self.max_duration_s = float(max_duration_s)

    def evaluate(
        self,
        elapsed_time_s,
        step_count,
        *,
        completed=False,
        unstable=False,
        cancelled=False,
    ):
        """Return terminal status, or None while the mission is running."""
        if not math.isfinite(float(elapsed_time_s)):
            raise ValueError('elapsed_time_s must be finite')
        if elapsed_time_s < 0.0:
            raise ValueError('elapsed_time_s must be non-negative')
        if not isinstance(step_count, int) or step_count < 0:
            raise ValueError('step_count must be a nonnegative integer')

        reason = None
        if cancelled:
            reason = TerminationReason.CANCELLED
        elif unstable:
            reason = TerminationReason.UNSTABLE
        elif completed:
            reason = TerminationReason.COMPLETED
        elif elapsed_time_s >= self.max_duration_s:
            reason = TerminationReason.TIMEOUT

        if reason is None:
            return None
        return MissionStatus(
            reason=reason,
            elapsed_time_s=float(elapsed_time_s),
            step_count=step_count,
        )
