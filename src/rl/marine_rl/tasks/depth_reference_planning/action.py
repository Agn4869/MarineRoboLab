# Copyright 2026 WangHR
# Licensed under the MIT License.

"""High-level action mapping for bounded depth-reference motion."""

import math

from marine_rl.common.scenario import DepthScenario
import numpy as np


def normalized_reference_action(action):
    """Return one finite reference-rate action clipped to ``[-1, 1]``."""
    values = np.asarray(action, dtype=float).reshape(-1)
    if values.size != 1 or not math.isfinite(float(values[0])):
        raise ValueError('action must contain one finite scalar')
    return float(np.clip(values[0], -1.0, 1.0))


def advance_reference(
    action,
    current_reference_depth_m,
    maximum_reference_rate_m_s,
    scenario,
):
    """Advance and clip one positive-down depth reference."""
    if not isinstance(scenario, DepthScenario):
        raise TypeError('scenario must be a DepthScenario')
    normalized_action = normalized_reference_action(action)
    reference_rate = normalized_action * maximum_reference_rate_m_s
    next_reference = float(np.clip(
        current_reference_depth_m + reference_rate * scenario.dt,
        0.0,
        scenario.maximum_depth_m,
    ))
    return normalized_action, reference_rate, next_reference
