# Copyright 2026 WangHR
# Licensed under the MIT License.

"""
Otter-style three-degree-of-freedom surface-vessel dynamics.

The model parameters and equations are adapted from the Otter model in
Python Vehicle Simulator by Thor I. Fossen, distributed under the MIT License.
"""

from dataclasses import dataclass

import numpy as np

from simulation.core.angles import wrap_to_pi
from simulation.core.simulator_3dof import (
    forward_euler,
    pose_derivative_ned,
)


@dataclass
class VesselState:
    """Store the complete state required by one integration step."""

    # NED 位姿：[north, east, heading]
    pose_ned: np.ndarray

    # FRD 船体速度：[surge, sway-right, clockwise-yaw-rate]
    velocity_frd: np.ndarray

    # 左右推进器实际转速，单位 rad/s。
    propeller_speed: np.ndarray


@dataclass
class TwinThrusterCommand:
    """Command the desired left and right propeller shaft speeds."""

    left_rad_s: float
    right_rad_s: float


class Otter3DOF:
    """Simulate an Otter-style twin-thruster surface vessel in 3DOF."""

    def __init__(self):
        """Initialize the model using parameters adapted from PVS Otter."""
        # 3DOF 系统质量矩阵，包括刚体质量和附加质量。
        #
        # 第二行和第三行的 12.25 表示横荡和艏摇存在耦合：
        # 船发生艏摇加速度时，也可能产生横向加速度。
        self.mass_matrix = np.array(
            [
                [85.5, 0.0, 0.0],
                [0.0, 162.5, 12.25],
                [0.0, 12.25, 42.6514502],
            ]
        )

        # 线性水动力阻尼矩阵。
        self.linear_damping = np.diag(
            [
                77.55443235,
                162.5,
                42.6514502,
            ]
        )

        # PVS Otter 在艏摇方向使用的非线性阻尼系数。
        self.yaw_quadratic_damping = 10.0 * self.linear_damping[2, 2]

        # 左右推进器距离船体中心线均为 0.395 m。
        self.thruster_arm = 0.395

        # 正转和反转时的推力系数不同。
        self.thrust_coefficient_forward = 0.01108
        self.thrust_coefficient_reverse = 0.006445

        # 推进器轴转速的物理限制。
        self.propeller_speed_min = -101.7366655
        self.propeller_speed_max = 103.9308643

        # 推进器一阶动态的时间常数，单位为秒。
        self.propeller_time_constant = 0.1

    @staticmethod
    def _vector(values, size, name):
        """Convert input data to a validated one-dimensional vector."""
        vector = np.asarray(values, dtype=float)

        if vector.shape != (size,):
            raise ValueError(
                f'{name} must have shape ({size},), got {vector.shape}'
            )

        return vector

    def _propeller_thrust(self, propeller_speed):
        """Convert left and right shaft speeds into thrust forces."""
        speed = self._vector(
            propeller_speed,
            2,
            'propeller_speed',
        )

        # 正转和反转使用不同的实验推力系数。
        coefficients = np.where(
            speed >= 0.0,
            self.thrust_coefficient_forward,
            self.thrust_coefficient_reverse,
        )

        # 推进器推力模型：T = k * n * |n|。
        return coefficients * speed * np.abs(speed)

    def _coriolis_matrix(self, velocity_frd):
        """Calculate the planar Coriolis and centripetal matrix."""
        surge, sway, yaw_rate = velocity_frd

        m11 = self.mass_matrix[0, 0]
        m22 = self.mass_matrix[1, 1]
        m23 = self.mass_matrix[1, 2]

        sway_yaw_momentum = m22 * sway + m23 * yaw_rate

        # 这个矩阵是反对称矩阵，因此不会凭空增加系统能量。
        return np.array(
            [
                [0.0, 0.0, -sway_yaw_momentum],
                [0.0, 0.0, m11 * surge],
                [sway_yaw_momentum, -m11 * surge, 0.0],
            ]
        )

    def _damping_force(self, velocity_frd):
        """Calculate linear and nonlinear hydrodynamic damping."""
        velocity = self._vector(
            velocity_frd,
            3,
            'velocity_frd',
        )

        damping = self.linear_damping @ velocity

        # PVS Otter 使用附加的非线性艏摇阻尼。
        damping[2] += (
            self.yaw_quadratic_damping
            * abs(velocity[2])
            * velocity[2]
        )

        return damping

    def _generalized_force(
        self,
        propeller_speed,
        external_generalized_force=None,
    ):
        """Calculate total body-frame force [X, Y, N]."""
        thrust_left, thrust_right = self._propeller_thrust(
            propeller_speed
        )

        # 两个推进器共同产生纵向力。
        surge_force = thrust_left + thrust_right

        # 左侧推力更大时产生正艏摇力矩，即顺时针右转。
        yaw_moment = self.thruster_arm * (
            thrust_left - thrust_right
        )

        propulsion_force = np.array(
            [
                surge_force,
                0.0,
                yaw_moment,
            ]
        )

        if external_generalized_force is None:
            external_force = np.zeros(3)
        else:
            external_force = self._vector(
                external_generalized_force,
                3,
                'external_generalized_force',
            )

        # 外部广义力的单位依次为 [N, N, N·m]。
        return propulsion_force + external_force

    def _acceleration_matrix(
        self,
        velocity_frd,
        propeller_speed,
        external_generalized_force=None,
    ):
        """Calculate acceleration using the standard matrix equation."""
        velocity = self._vector(
            velocity_frd,
            3,
            'velocity_frd',
        )

        generalized_force = self._generalized_force(
            propeller_speed,
            external_generalized_force,
        )

        coriolis = self._coriolis_matrix(velocity)
        damping = self._damping_force(velocity)

        # M * nu_dot = tau - C(nu) * nu - D(nu) * nu
        right_hand_side = (
            generalized_force
            - coriolis @ velocity
            - damping
        )

        return np.linalg.solve(
            self.mass_matrix,
            right_hand_side,
        )

    def _acceleration_expanded(
        self,
        velocity_frd,
        propeller_speed,
        external_generalized_force=None,
    ):
        """Calculate surge, sway, and yaw accelerations explicitly."""
        velocity = self._vector(
            velocity_frd,
            3,
            'velocity_frd',
        )

        surge, sway, yaw_rate = velocity

        surge_force, sway_force, yaw_moment = (
            self._generalized_force(
                propeller_speed,
                external_generalized_force,
            )
        )

        damping = self._damping_force(velocity)

        m11 = self.mass_matrix[0, 0]
        m22 = self.mass_matrix[1, 1]
        m23 = self.mass_matrix[1, 2]
        m33 = self.mass_matrix[2, 2]

        # 纵荡方向的合力。
        surge_right_hand_side = (
            surge_force
            + (m22 * sway + m23 * yaw_rate) * yaw_rate
            - damping[0]
        )

        # 横荡方向的合力。
        sway_right_hand_side = (
            sway_force
            - m11 * surge * yaw_rate
            - damping[1]
        )

        # 艏摇方向的合力矩。
        yaw_right_hand_side = (
            yaw_moment
            - (m22 - m11) * surge * sway
            - m23 * surge * yaw_rate
            - damping[2]
        )

        surge_acceleration = (
            surge_right_hand_side / m11
        )

        # 横荡与艏摇的质量矩阵存在耦合，需要求解 2×2 方程。
        determinant = m22 * m33 - m23**2

        sway_acceleration = (
            m33 * sway_right_hand_side
            - m23 * yaw_right_hand_side
        ) / determinant

        yaw_acceleration = (
            -m23 * sway_right_hand_side
            + m22 * yaw_right_hand_side
        ) / determinant

        return np.array(
            [
                surge_acceleration,
                sway_acceleration,
                yaw_acceleration,
            ]
        )

    def acceleration(
        self,
        velocity_frd,
        propeller_speed,
        external_generalized_force=None,
    ):
        """Return [surge, sway, yaw] acceleration in body FRD."""
        # 默认使用展开形式，方便查看三个加速度的具体来源。
        return self._acceleration_expanded(
            velocity_frd,
            propeller_speed,
            external_generalized_force,
        )

    def step(self, state, command, dt):
        """Advance the vessel state by one fixed simulation step."""
        if dt <= 0.0:
            raise ValueError('dt must be positive')

        pose = self._vector(state.pose_ned, 3, 'pose_ned')
        velocity = self._vector(
            state.velocity_frd,
            3,
            'velocity_frd',
        )
        actual_speed = self._vector(
            state.propeller_speed,
            2,
            'propeller_speed',
        )

        command_speed = np.array(
            [
                command.left_rad_s,
                command.right_rad_s,
            ],
            dtype=float,
        )

        # 指令和实际转速都限制在推进器允许范围内。
        command_speed = np.clip(
            command_speed,
            self.propeller_speed_min,
            self.propeller_speed_max,
        )
        actual_speed = np.clip(
            actual_speed,
            self.propeller_speed_min,
            self.propeller_speed_max,
        )

        # 动力学模型只负责输出 [u_dot, v_dot, r_dot]。
        velocity_derivative = self.acceleration(
            velocity,
            actual_speed,
        )

        pose_derivative = pose_derivative_ned(
            pose,
            velocity,
        )

        # 推进器不是瞬间达到指令，而是采用一阶惯性响应。
        propeller_derivative = (
            command_speed - actual_speed
        ) / self.propeller_time_constant

        # 动力学、运动学和执行器状态统一采用显式 Euler 积分。
        next_pose = forward_euler(
            pose,
            pose_derivative,
            dt,
        )
        next_velocity = forward_euler(
            velocity,
            velocity_derivative,
            dt,
        )
        next_propeller_speed = forward_euler(
            actual_speed,
            propeller_derivative,
            dt,
        )

        next_pose[2] = wrap_to_pi(next_pose[2])
        next_propeller_speed = np.clip(
            next_propeller_speed,
            self.propeller_speed_min,
            self.propeller_speed_max,
        )

        return VesselState(
            pose_ned=next_pose,
            velocity_frd=next_velocity,
            propeller_speed=next_propeller_speed,
        )
