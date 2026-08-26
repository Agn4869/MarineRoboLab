# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for angle transformations used by plotting code."""

import numpy as np
import pytest

from simulation.visualization.angles import unwrap_angle_sequence


def test_unwrap_angle_sequence_keeps_plot_history_continuous():
    """A wrapped heading history should cross 180 degrees continuously."""
    wrapped = np.deg2rad([170.0, 179.0, -179.0, -170.0])
    expected = np.deg2rad([170.0, 179.0, 181.0, 190.0])
    np.testing.assert_allclose(
        unwrap_angle_sequence(wrapped),
        expected,
        rtol=0.0,
        atol=1e-12,
    )


def test_unwrap_angle_sequence_rejects_non_vector_input():
    """Plot histories must be represented by one-dimensional arrays."""
    with pytest.raises(ValueError, match="one-dimensional"):
        unwrap_angle_sequence([[0.0, 1.0]])


def test_unwrap_angle_sequence_rejects_non_finite_values():
    """NaN and infinity should not enter presentation histories."""
    with pytest.raises(ValueError, match="finite"):
        unwrap_angle_sequence([0.0, np.nan])
