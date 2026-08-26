# Copyright 2026 WangHR
# Licensed under the MIT License.

"""High-level task that supplies depth references to a PID controller."""

from marine_rl.tasks.depth_reference_planning.env import (
    DepthReferenceEnv,
    DepthReferencePlanningConfig,
)

__all__ = [
    'DepthReferenceEnv',
    'DepthReferencePlanningConfig',
]
