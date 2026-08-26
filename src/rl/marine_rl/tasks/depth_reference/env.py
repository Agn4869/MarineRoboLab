# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Compatibility imports for the renamed reference-planning task."""

from marine_rl.common.scenario import DepthScenario
from marine_rl.tasks.depth_reference_planning.env import (
    DepthReferenceEnv,
    DepthReferencePlanningConfig,
)


class DepthReferenceTaskConfig(DepthReferencePlanningConfig):
    """Preserve the former ``task=`` constructor keyword."""

    def __init__(self, task=None, **values):
        """Build a planning configuration from the former task name."""
        super().__init__(
            scenario=task or DepthScenario(),
            **values,
        )


__all__ = [
    'DepthReferenceEnv',
    'DepthReferencePlanningConfig',
    'DepthReferenceTaskConfig',
]
