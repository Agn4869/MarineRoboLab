# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Low-level normalized-action to ArmsAUV-command mapping."""

import math

from marine_rl.common.scenario import DepthScenario
import numpy as np
from simulation.dynamics.armsauv_longitudinal import ArmsAUVCommand


def normalized_stern_action(action):
    """Return one finite policy action clipped to ``[-1, 1]``."""
    values = np.asarray(action, dtype=float).reshape(-1)
    if values.size != 1 or not math.isfinite(float(values[0])):
        raise ValueError('action must contain one finite scalar')
    return float(np.clip(values[0], -1.0, 1.0))


def command_from_action(action, scenario):
    """Map one normalized policy action to a model-specific command."""
    if not isinstance(scenario, DepthScenario):
        raise TypeError('scenario must be a DepthScenario')
    normalized_action = normalized_stern_action(action)
    command = ArmsAUVCommand(
        propeller_force_n=scenario.propeller_force_n,
        stern_angle_rad=normalized_action * scenario.stern_limit_rad,
    )
    return normalized_action, command
