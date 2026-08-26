# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Training tasks and policy adapters for the marine simulation stack."""

from marine_rl.common.scenario import DepthScenario
from marine_rl.tasks.cooperative_data_collection.env import (
    CooperativeDataCollectionEnv,
    DataCollectionScenario,
)
from marine_rl.tasks.depth_actuator_control.env import DepthActuatorEnv
from marine_rl.tasks.depth_reference_planning.env import (
    DepthReferenceEnv,
    DepthReferencePlanningConfig,
)

__all__ = [
    'CooperativeDataCollectionEnv',
    'DataCollectionScenario',
    'DepthActuatorEnv',
    'DepthReferenceEnv',
    'DepthReferencePlanningConfig',
    'DepthScenario',
]
