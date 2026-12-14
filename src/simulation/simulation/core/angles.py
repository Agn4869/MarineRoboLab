# Copyright 2026 WangHR
# Licensed under the MIT License.

"""
Scalar angular normalization and difference primitives.

标量角度归一化与角度差计算基础函数。
"""

import math


def wrap_to_pi(angle_rad):
    """
    Wrap one radian angle to the interval [-pi, pi).

    将输入弧度角归一化到区间 [-π, π)。

    Args:
        angle_rad: Angle in radians.
            输入角度，单位为弧度。

    Returns
    -------
        The wrapped angle in the interval [-pi, pi).
        归一化到区间 [-π, π) 的角度。

    """
    return (float(angle_rad) + math.pi) % (2.0 * math.pi) - math.pi


def shortest_angle_difference_rad(target_rad, current_rad):
    """
    Return the shortest signed rotation from current to target.

    返回从当前角度转向目标角度的最短有符号角度差。

    Args:
        target_rad: Target angle in radians.
            目标角度，单位为弧度。
        current_rad: Current angle in radians.
            当前角度，单位为弧度。

    Returns
    -------
        The signed angular difference in the interval [-pi, pi).
        位于区间 [-π, π) 内的有符号角度差。

    """
    return wrap_to_pi(float(target_rad) - float(current_rad))
