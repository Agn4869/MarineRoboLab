# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for shared numerical input validation."""

import numpy as np

import pytest

from simulation.core.validation import (
    validated_matrix,
    validated_scalar,
    validated_vector,
)


def test_validated_scalar_returns_finite_float():
    """A scalar-like finite input should become a Python float."""
    assert validated_scalar(np.float64(0.1), 'dt') == pytest.approx(0.1)
    assert isinstance(validated_scalar(2, 'gain'), float)


@pytest.mark.parametrize('value', ([1.0], np.nan, np.inf))
def test_validated_scalar_rejects_nonscalar_or_nonfinite_input(value):
    """Scalar validation should reject arrays, NaN, and infinity."""
    with pytest.raises(ValueError):
        validated_scalar(value, 'value')


def test_validated_vector_accepts_only_requested_finite_shape():
    """Vector validation should enforce length, rank, and finiteness."""
    vector = validated_vector([1, 2, 3], 3, 'vector')

    np.testing.assert_allclose(vector, np.array([1.0, 2.0, 3.0]))

    with pytest.raises(ValueError, match='shape'):
        validated_vector([[1.0, 2.0, 3.0]], 3, 'vector')
    with pytest.raises(ValueError, match='finite'):
        validated_vector([1.0, np.nan, 3.0], 3, 'vector')


def test_validated_matrix_accepts_only_requested_finite_shape():
    """Matrix validation should enforce two-dimensional shape and values."""
    matrix = validated_matrix([[1, 2], [3, 4]], (2, 2), 'matrix')

    np.testing.assert_allclose(
        matrix,
        np.array([[1.0, 2.0], [3.0, 4.0]]),
    )

    with pytest.raises(ValueError, match='shape'):
        validated_matrix(np.zeros((2, 3)), (2, 2), 'matrix')
    with pytest.raises(ValueError, match='finite'):
        validated_matrix([[1.0, 2.0], [3.0, np.inf]], (2, 2), 'matrix')


@pytest.mark.parametrize('size', (0, -1, 3.0, True))
def test_validated_vector_rejects_invalid_requested_size(size):
    """The vector contract should require a positive integer length."""
    with pytest.raises(ValueError, match='positive integer'):
        validated_vector([1.0], size, 'vector')


@pytest.mark.parametrize(
    'shape',
    ((2,), [2, 2], (0, 2), (2.0, 2), (True, 2)),
)
def test_validated_matrix_rejects_invalid_requested_shape(shape):
    """The matrix contract should require two positive integer axes."""
    with pytest.raises(ValueError, match='two positive integers'):
        validated_matrix([[1.0]], shape, 'matrix')
