# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Angle transformations used only for presentation and plotting."""

import numpy as np


def unwrap_angle_sequence(angle_rad):
    """Unwrap a one-dimensional radian history for continuous plotting."""
    angles = np.asarray(angle_rad, dtype=float)
    if angles.ndim != 1:
        raise ValueError(
            "angle_rad must be a one-dimensional sequence, "
            f"got shape {angles.shape}"
        )
    if not np.all(np.isfinite(angles)):
        raise ValueError("angle_rad must contain finite values")
    return np.unwrap(angles)
