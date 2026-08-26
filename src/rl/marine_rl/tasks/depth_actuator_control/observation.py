# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Observation mapping for direct stern-plane depth control."""

from marine_rl.common.scenario import depth_rate_m_s
import numpy as np


OBSERVATION_SIZE = 7


def build_observation(state, target_depth_m, previous_stern_rad):
    """Build ``[error, depth rate, pitch, q, u, w, previous stern]``."""
    return np.array(
        [
            float(target_depth_m) - state.depth_m,
            depth_rate_m_s(state),
            state.pitch_rad,
            state.pitch_rate_rad_s,
            state.surge_m_s,
            state.heave_m_s,
            float(previous_stern_rad),
        ],
        dtype=np.float32,
    )
