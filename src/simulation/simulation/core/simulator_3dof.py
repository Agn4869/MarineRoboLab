# Copyright 2026 WangHR
# Licensed under the MIT License.

"""
Readable fixed-step simulation flow for planar 3DOF vessel models.

The simulation order is:
1. Dynamics calculates [u_dot, v_dot, r_dot].
2. Kinematics calculates [north_dot, east_dot, heading_dot].
3. Forward Euler updates velocity and pose.
4. Frame conversion exposes the internal NED/FRD state to ROS ENU/FLU.
"""

from dataclasses import dataclass

import numpy as np

from simulation.core.angles import wrap_to_pi
from simulation.core.frames import (
    pose_ned_to_enu,
    velocity_frd_to_flu,
)
from simulation.core.validation import (
    validated_scalar,
    validated_vector,
)
from simulation.environment.current import ConstantCurrentNED
from simulation.environment.disturbance import (
    AccelerationDisturbance3DOF,
)
from simulation.environment.relative_motion import (
    calculate_relative_motion,
)


@dataclass(frozen=True)
class SimulationState3DOF:
    """Store NED pose and FRD generalized velocity for a planar vessel."""

    pose_ned: np.ndarray
    velocity_frd: np.ndarray


@dataclass(frozen=True)
class SimulationStepResult3DOF:
    """Expose the next state and every important intermediate signal."""

    state: SimulationState3DOF
    model_acceleration_frd: np.ndarray
    disturbance_acceleration_frd: np.ndarray
    total_acceleration_frd: np.ndarray
    pose_derivative_ned: np.ndarray
    ground_velocity_ned: np.ndarray
    current_velocity_ned: np.ndarray
    course_rad: float
    sideslip_rad: float


def pose_derivative_ned(pose_ned, velocity_frd):
    """Convert FRD body velocity into NED pose change rate."""
    pose = validated_vector(pose_ned, 3, 'pose_ned')
    velocity = validated_vector(
        velocity_frd,
        3,
        'velocity_frd',
    )

    heading = pose[2]
    surge, sway, yaw_rate = velocity

    # NED/FRD 运动学：船体向前/向右速度转换为向北/向东速度。
    north_rate = (
        np.cos(heading) * surge
        - np.sin(heading) * sway
    )
    east_rate = (
        np.sin(heading) * surge
        + np.cos(heading) * sway
    )

    return np.array([north_rate, east_rate, yaw_rate])


def forward_euler(value, derivative, dt):
    """Advance one value using next = current + dt * derivative."""
    time_step = validated_scalar(dt, 'dt')
    if time_step <= 0.0:
        raise ValueError('dt must be positive')

    current_value = np.asarray(value, dtype=float)
    current_derivative = np.asarray(derivative, dtype=float)

    if current_value.shape != current_derivative.shape:
        raise ValueError(
            'value and derivative must have the same shape, '
            f'got {current_value.shape} and {current_derivative.shape}'
        )

    if not np.all(np.isfinite(current_value)):
        raise ValueError('value must contain finite values')
    if not np.all(np.isfinite(current_derivative)):
        raise ValueError('derivative must contain finite values')

    return current_value + time_step * current_derivative


class PlanarSimulator3DOF:
    """Turn an acceleration-only model into a complete one-step simulator."""

    def __init__(self, acceleration_model, stability_monitor=None):
        """Store an acceleration model and an optional stability monitor."""
        self.acceleration_model = acceleration_model
        self.stability_monitor = stability_monitor

    def step(
        self,
        state,
        command,
        dt,
        *,
        current=None,
        acceleration_disturbance=None,
    ):
        """Run one step and return only the next state."""
        result = self.step_observed(
            state,
            command,
            dt,
            current=current,
            acceleration_disturbance=acceleration_disturbance,
        )
        return result.state

    def step_observed(
        self,
        state,
        command,
        dt,
        *,
        current=None,
        acceleration_disturbance=None,
    ):
        """Run one step and expose dynamics, environment and kinematics."""
        # 1. 动力学：水相对速度和控制输入决定模型加速度。
        model_acceleration = validated_vector(
            self.acceleration_model.acceleration(
                state.velocity_frd,
                command,
            ),
            3,
            'acceleration model output',
        )

        disturbance = acceleration_disturbance or (
            AccelerationDisturbance3DOF()
        )
        if not isinstance(disturbance, AccelerationDisturbance3DOF):
            raise TypeError(
                'acceleration_disturbance must be an '
                'AccelerationDisturbance3DOF'
            )
        disturbance_acceleration = disturbance.vector_frd()
        total_acceleration = (
            model_acceleration + disturbance_acceleration
        )

        # 2. 环境与运动学：当前时刻速度先转换成对地速度。
        active_current = current or ConstantCurrentNED()
        if not isinstance(active_current, ConstantCurrentNED):
            raise TypeError('current must be a ConstantCurrentNED')
        relative_motion = calculate_relative_motion(
            state.velocity_frd,
            state.pose_ned[2],
            active_current,
        )
        pose_derivative = np.array(
            [
                relative_motion.ground_velocity_ned[0],
                relative_motion.ground_velocity_ned[1],
                state.velocity_frd[2],
            ],
            dtype=float,
        )

        # 3. 积分：两者都使用当前时刻信号，匹配显式 Simulink 顺序。
        next_pose = forward_euler(
            state.pose_ned,
            pose_derivative,
            dt,
        )
        next_velocity = forward_euler(
            state.velocity_frd,
            total_acceleration,
            dt,
        )

        # 稳定性监视器是可选的；不配置时不增加模型使用门槛。
        if self.stability_monitor is not None:
            self.stability_monitor.observe(
                velocity_frd=next_velocity,
                acceleration_frd=total_acceleration,
                dt=dt,
            )

        next_pose[2] = wrap_to_pi(next_pose[2])

        next_state = SimulationState3DOF(
            pose_ned=next_pose,
            velocity_frd=next_velocity,
        )
        return SimulationStepResult3DOF(
            state=next_state,
            model_acceleration_frd=model_acceleration.copy(),
            disturbance_acceleration_frd=(
                disturbance_acceleration.copy()
            ),
            total_acceleration_frd=total_acceleration.copy(),
            pose_derivative_ned=pose_derivative.copy(),
            ground_velocity_ned=(
                relative_motion.ground_velocity_ned.copy()
            ),
            current_velocity_ned=(
                active_current.velocity_ned().copy()
            ),
            course_rad=relative_motion.course_rad,
            sideslip_rad=relative_motion.sideslip_rad,
        )


def state_to_ros(state):
    """Convert internal NED/FRD state to ROS ENU/FLU representation."""
    # 内部动力学始终保持 NED 世界坐标和 FRD 船体坐标。
    pose_enu = pose_ned_to_enu(state.pose_ned)
    velocity_flu = velocity_frd_to_flu(state.velocity_frd)

    return pose_enu, velocity_flu


def run_fixed_command(step_model, initial_state, command, dt, step_count):
    """Run a model for a fixed number of steps using one constant command."""
    if not isinstance(step_count, int) or step_count < 0:
        raise ValueError('step_count must be a nonnegative integer')

    history = [initial_state]
    state = initial_state

    for _ in range(step_count):
        state = step_model.step(state, command, dt)
        history.append(state)

    return history
