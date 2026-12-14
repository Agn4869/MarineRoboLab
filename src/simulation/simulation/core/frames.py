# Copyright 2026 WangHR
# Licensed under the MIT License.

"""
Convert between marine NED/FRD and ROS ENU/FLU conventions.

在航海 NED/FRD 约定与 ROS ENU/FLU 约定之间进行转换。
"""

import numpy as np

from simulation.core.angles import wrap_to_pi
from simulation.core.validation import validated_vector


# Jacobian for converting small NED pose perturbations into ENU ones.
# 将 NED 位姿小扰动转换为 ENU 位姿小扰动的雅可比矩阵。
#
# NED pose / NED 位姿: [north, east, heading]
# ENU pose / ENU 位姿: [east, north, yaw]
#
# Position conversion / 位置转换:
#   east_ENU  = east_NED
#   north_ENU = north_NED
#
# Angle conversion / 角度转换:
#   yaw_ENU = pi / 2 - heading_NED
#
# The derivative of yaw with respect to heading is therefore -1.
# 因此 yaw 对 heading 的导数为 -1。
#
# This Jacobian stores only slopes and signs. It cannot store the constant
# pi / 2 offset, so it converts perturbations, errors, and covariance rather
# than a complete pose. Covariance conversion uses P_enu = J @ P_ned @ J.T.
# 雅可比矩阵只保存斜率与符号，不能保存 pi / 2 常量偏移。因此它用于
# 转换小扰动、误差和协方差，而不是直接转换完整位姿。协方差转换公式为
# P_enu = J @ P_ned @ J.T。
NED_TO_ENU_POSE_JACOBIAN = np.array(
    [
        [0.0, 1.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, -1.0],
    ]
)


# Jacobian for converting body velocity from FRD to ROS FLU.
# 将船体速度从 FRD 转换为 ROS FLU 的雅可比矩阵。
#
# FRD: Forward, Right, Down / 前、右、下
# FLU: Forward, Left, Up / 前、左、上
#
# Forward keeps its sign, right becomes left, and down becomes up. For the
# planar [surge, sway, yaw-rate] vector this gives [u, v, r] -> [u, -v, -r].
# 前向轴符号不变，右向轴变为左向轴，下向轴变为上向轴。对于平面运动的
# [纵荡、横荡、艏摇角速度] 向量，即 [u, v, r] -> [u, -v, -r]。
FRD_TO_FLU_VELOCITY_JACOBIAN = np.diag([1.0, -1.0, -1.0])


def pose_ned_to_enu(pose_ned):
    """
    Convert a marine NED pose into a ROS ENU pose.

    将航海 NED 位姿转换为 ROS ENU 位姿。

    Args:
        pose_ned: ``[north, east, heading]`` in metres and radians.
            以米和弧度表示的 ``[北向位置, 东向位置, 航向角]``。

    Returns
    -------
        ``[east, north, yaw]`` in metres and radians.
        以米和弧度表示的 ``[东向位置, 北向位置, 偏航角]``。

    """
    north, east, heading = validated_vector(
        pose_ned,
        3,
        'pose_ned',
    )

    # Marine heading is zero at north and positive clockwise. ROS yaw is
    # zero at east and positive counter-clockwise, hence the pi / 2 offset.
    # 航海 heading 以北为零、顺时针为正；ROS yaw 以东为零、逆时针
    # 为正，因此完整角度转换必须包含 pi / 2 的常量偏移。
    yaw = wrap_to_pi(np.pi / 2.0 - heading)

    # ROS ENU position order is [east, north].
    # ROS ENU 的位置顺序为 [东, 北]。
    return np.array([east, north, yaw])


def pose_enu_to_ned(pose_enu):
    """
    Convert a ROS ENU pose into a marine NED pose.

    将 ROS ENU 位姿转换为航海 NED 位姿。

    Args:
        pose_enu: ``[east, north, yaw]`` in metres and radians.
            以米和弧度表示的 ``[东向位置, 北向位置, 偏航角]``。

    Returns
    -------
        ``[north, east, heading]`` in metres and radians.
        以米和弧度表示的 ``[北向位置, 东向位置, 航向角]``。

    """
    east, north, yaw = validated_vector(
        pose_enu,
        3,
        'pose_enu',
    )

    # The inverse angle conversion has the same algebraic form.
    # 逆向角度转换在代数形式上与正向公式相同。
    heading = wrap_to_pi(np.pi / 2.0 - yaw)

    return np.array([north, east, heading])


def velocity_frd_to_flu(velocity_frd):
    """
    Convert marine FRD velocity into ROS FLU velocity.

    将航海 FRD 速度转换为 ROS FLU 速度。

    Args:
        velocity_frd: ``[surge, sway-right, clockwise-yaw-rate]``.
            ``[纵荡速度, 向右横荡速度, 顺时针艏摇角速度]``。

    Returns
    -------
        ROS FLU velocity ``[surge, sway-left, ccw-yaw-rate]``.
        ROS FLU 速度 ``[纵荡速度, 向左横荡速度, 逆时针艏摇角速度]``。

    """
    velocity = validated_vector(
        velocity_frd,
        3,
        'velocity_frd',
    )

    # ``@`` is Python's matrix-multiplication operator.
    # ``@`` 是 Python 的矩阵乘法运算符。
    return FRD_TO_FLU_VELOCITY_JACOBIAN @ velocity


def velocity_flu_to_frd(velocity_flu):
    """
    Convert ROS FLU velocity into marine FRD velocity.

    将 ROS FLU 速度转换为航海 FRD 速度。

    Args:
        velocity_flu: ``[surge, sway-left, ccw-yaw-rate]``.
            ``[纵荡速度, 向左横荡速度, 逆时针艏摇角速度]``。

    Returns
    -------
        Marine FRD velocity ``[surge, sway-right, clockwise-yaw-rate]``.
        航海 FRD 速度 ``[纵荡速度, 向右横荡速度, 顺时针艏摇角速度]``。

    """
    velocity = validated_vector(
        velocity_flu,
        3,
        'velocity_flu',
    )

    # This diagonal transform is its own inverse, so the reverse conversion
    # uses the same matrix.
    # 该对角变换矩阵的逆矩阵等于自身，因此反向转换仍使用同一矩阵。
    return FRD_TO_FLU_VELOCITY_JACOBIAN @ velocity
