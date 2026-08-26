# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Compact SI-unit reward for direct depth actuation."""


def compute_reward(
    state,
    target_depth_m,
    stern_angle_rad,
    previous_stern_rad,
):
    """Penalize depth error, attitude motion and actuator effort."""
    depth_error = abs(float(target_depth_m) - state.depth_m)
    action_delta = abs(float(stern_angle_rad) - previous_stern_rad)
    return -(
        depth_error
        + 0.20 * abs(state.pitch_rad)
        + 0.10 * abs(state.pitch_rate_rad_s)
        + 0.02 * abs(float(stern_angle_rad))
        + 0.02 * action_delta
    )
