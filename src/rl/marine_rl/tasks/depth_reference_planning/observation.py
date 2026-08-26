# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Observation mapping for high-level depth-reference planning."""

from marine_rl.common.scenario import depth_rate_m_s
import numpy as np


OBSERVATION_SIZE = 9


def build_observation(
    state,
    target_depth_m,
    reference_depth_m,
    previous_stern_rad,
):
    """Build mission, reference, motion and previous-command context."""
    return np.array(
        [
            float(target_depth_m) - state.depth_m,
            float(target_depth_m) - float(reference_depth_m),
            float(reference_depth_m) - state.depth_m,
            depth_rate_m_s(state),
            state.pitch_rad,
            state.pitch_rate_rad_s,
            state.surge_m_s,
            state.heave_m_s,
            float(previous_stern_rad),
        ],
        dtype=np.float32,
    )
