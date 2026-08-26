# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for marine and ROS coordinate-frame conversions."""

import numpy as np

import pytest

from simulation.core.frames import (
    pose_enu_to_ned,
    pose_ned_to_enu,
    velocity_flu_to_frd,
    velocity_frd_to_flu,
)


def test_north_heading_becomes_positive_enu_yaw():
    """A north-facing vessel should have an ENU yaw of positive 90 degrees."""
    # NED：[北向位置10米，东向位置0米，船头朝北]
    pose_ned = np.array([10.0, 0.0, 0.0])

    # ENU 应为：[东向位置0米，北向位置10米，yaw为90度]
    expected_enu = np.array([0.0, 10.0, np.pi / 2.0])

    actual_enu = pose_ned_to_enu(pose_ned)

    np.testing.assert_allclose(
        actual_enu,
        expected_enu,
        rtol=0.0,
        atol=1e-12,
    )


def test_east_heading_becomes_zero_enu_yaw():
    """An east-facing vessel should have an ENU yaw of zero."""
    # NED 中 heading = pi/2 表示船头朝东。
    pose_ned = np.array([0.0, 10.0, np.pi / 2.0])
    expected_enu = np.array([10.0, 0.0, 0.0])

    actual_enu = pose_ned_to_enu(pose_ned)

    np.testing.assert_allclose(
        actual_enu,
        expected_enu,
        rtol=0.0,
        atol=1e-12,
    )


def test_frd_velocity_becomes_flu_velocity():
    """FRD sway and yaw-rate signs should reverse in ROS FLU."""
    # FRD：[向前速度，向右速度，顺时针艏摇角速度]
    velocity_frd = np.array([2.0, 0.5, 0.1])

    # FLU 中左为正、逆时针为正，因此后两项取反。
    expected_flu = np.array([2.0, -0.5, -0.1])

    actual_flu = velocity_frd_to_flu(velocity_frd)

    np.testing.assert_allclose(
        actual_flu,
        expected_flu,
        rtol=0.0,
        atol=1e-12,
    )

    # 再转换回来，应该恢复原始 FRD 速度。
    restored_frd = velocity_flu_to_frd(actual_flu)

    np.testing.assert_allclose(
        restored_frd,
        velocity_frd,
        rtol=0.0,
        atol=1e-12,
    )


def test_pose_round_trip_restores_original_value():
    """NED to ENU to NED should restore the original pose."""
    original_ned = np.array([12.0, -3.0, 0.4])

    pose_enu = pose_ned_to_enu(original_ned)
    restored_ned = pose_enu_to_ned(pose_enu)

    np.testing.assert_allclose(
        restored_ned,
        original_ned,
        rtol=0.0,
        atol=1e-12,
    )


def test_invalid_vector_shape_is_rejected():
    """Coordinate conversion should reject incorrectly shaped vectors."""
    # 双层方括号得到的形状是 (1, 3)，而不是我们要求的 (3,)。
    invalid_pose = np.array([[1.0, 2.0, 3.0]])

    with pytest.raises(ValueError, match='shape'):
        pose_ned_to_enu(invalid_pose)


def test_nonfinite_vector_is_rejected():
    """Coordinate conversion should reject NaN and infinity."""
    with pytest.raises(ValueError, match='finite'):
        velocity_frd_to_flu([1.0, np.inf, 0.0])
