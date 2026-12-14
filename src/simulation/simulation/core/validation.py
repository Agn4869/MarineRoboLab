# Copyright 2026 WangHR
# Licensed under the MIT License.

"""
Shared numerical input validation for simulation core modules.

仿真核心模块共享的数值输入校验工具。
"""

import numpy as np


def validated_scalar(value, name):
    """
    Convert input into a validated finite floating-point scalar.

    将输入转换为经过有限值检查的浮点标量。

    Args:
        value: Input scalar-like value.
            输入的标量类数值。
        name: Parameter name used in error messages.
            用于错误信息的参数名称。

    Returns
    -------
        A finite Python ``float``.
        有限的 Python ``float`` 标量。

    Raises
    ------
        ValueError: If the input is not scalar or is not finite.
            当输入不是标量或不是有限值时抛出。

    """
    scalar = np.asarray(value, dtype=float)
    if scalar.shape != ():
        raise ValueError(
            f'{name} must be a scalar, got shape {scalar.shape}'
        )

    result = float(scalar)
    if not np.isfinite(result):
        raise ValueError(f'{name} must be finite')
    return result


def validated_vector(values, size, name):
    """
    Convert input into a validated finite vector.

    将输入转换为经过形状与有限值检查的向量。

    Args:
        values: Input vector-like data.
            输入的向量类数据。
        size: Required vector length.
            要求的向量长度。
        name: Parameter name used in error messages.
            用于错误信息的参数名称。

    Returns
    -------
        A finite one-dimensional floating-point NumPy vector.
        有限的一维浮点 NumPy 向量。

    Raises
    ------
        ValueError: If ``size`` is invalid, the shape is wrong, or any
            element is not finite.
            当 ``size`` 无效、输入形状错误或含有非有限值时抛出。

    """
    if (
        not isinstance(size, int)
        or isinstance(size, bool)
        or size <= 0
    ):
        raise ValueError('size must be a positive integer')

    vector = np.asarray(values, dtype=float)
    expected_shape = (size,)
    if vector.shape != expected_shape:
        raise ValueError(
            f'{name} must have shape {expected_shape}, '
            f'got {vector.shape}'
        )
    if not np.all(np.isfinite(vector)):
        raise ValueError(f'{name} must contain finite values')
    return vector


def validated_matrix(values, shape, name):
    """
    Convert input into a validated finite matrix.

    将输入转换为经过形状与有限值检查的矩阵。

    Args:
        values: Input matrix-like data.
            输入的矩阵类数据。
        shape: Required two-dimensional matrix shape.
            要求的二维矩阵形状。
        name: Parameter name used in error messages.
            用于错误信息的参数名称。

    Returns
    -------
        A finite two-dimensional floating-point NumPy matrix.
        有限的二维浮点 NumPy 矩阵。

    Raises
    ------
        ValueError: If ``shape`` is invalid, the input shape is wrong,
            or any element is not finite.
            当 ``shape`` 无效、输入形状错误或含有非有限值时抛出。

    """
    valid_shape = (
        isinstance(shape, tuple)
        and len(shape) == 2
        and all(
            isinstance(dimension, int)
            and not isinstance(dimension, bool)
            and dimension > 0
            for dimension in shape
        )
    )
    if not valid_shape:
        raise ValueError(
            'shape must be a tuple of two positive integers'
        )

    matrix = np.asarray(values, dtype=float)
    if matrix.shape != shape:
        raise ValueError(
            f'{name} must have shape {shape}, got {matrix.shape}'
        )
    if not np.all(np.isfinite(matrix)):
        raise ValueError(f'{name} must contain finite values')
    return matrix
