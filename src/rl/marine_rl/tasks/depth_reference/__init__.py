# Copyright 2026 WangHR
# Licensed under the MIT License.

"""High-level RL task that supplies references to a PID controller."""

from marine_rl.tasks.depth_reference.env import (
    DepthReferenceEnv,
    DepthReferencePlanningConfig,
    DepthReferenceTaskConfig,
)

__all__ = [
    'DepthReferenceEnv',
    'DepthReferencePlanningConfig',
    'DepthReferenceTaskConfig',
]
