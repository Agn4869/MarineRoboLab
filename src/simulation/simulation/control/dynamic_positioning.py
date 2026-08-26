# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Nonlinear PID dynamic-positioning control for fully actuated vessels."""

import math

import numpy as np

from simulation.core.angles import (
    shortest_angle_difference_rad,
    wrap_to_pi,
)


class DynamicPositioningController:
    """Regulate north, east, and heading using pole-placement gains."""

    def __init__(
        self,
        inertia_matrix,
        damping_matrix,
        natural_frequency,
        damping_ratio,
        initial_desired_pose=(0.0, 0.0, 0.0),
    ):
        """Configure a fully actuated 3DOF dynamic-positioning loop."""
        self.inertia = _matrix(inertia_matrix, 'inertia_matrix')
        self.damping = _matrix(damping_matrix, 'damping_matrix')
        self.natural_frequency = _matrix(
            natural_frequency,
            'natural_frequency',
        )
        self.damping_ratio = _matrix(
            damping_ratio,
            'damping_ratio',
        )
        diagonal_frequency = np.diag(self.natural_frequency)
        if np.any(diagonal_frequency <= 0.0):
            raise ValueError(
                'natural_frequency diagonal values must be positive'
            )

        inertia_diagonal = np.diag(np.diag(self.inertia))
        damping_diagonal = np.diag(np.diag(self.damping))
        self.kp = (
            self.natural_frequency
            @ self.natural_frequency
            @ inertia_diagonal
        )
        self.kd = (
            2.0
            * self.damping_ratio
            @ self.natural_frequency
            @ inertia_diagonal
            - damping_diagonal
        )
        self.ki = self.natural_frequency @ self.kp / 10.0
        self.filter_time_constants = 5.0 / diagonal_frequency
        self.reset(initial_desired_pose)

    def reset(self, desired_pose=(0.0, 0.0, 0.0)):
        """Reset filtered desired pose and integral position error."""
        self.desired_pose = _vector(desired_pose, 'desired_pose')
        self.integral_error = np.zeros(3)

    def update(self, pose_ned, velocity_frd, reference_pose_ned, dt):
        """Return desired body force and moment ``[X, Y, N]``."""
        pose = _vector(pose_ned, 'pose_ned')
        velocity = _vector(velocity_frd, 'velocity_frd')
        reference = _vector(
            reference_pose_ned,
            'reference_pose_ned',
        )
        dt = float(dt)
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError('dt must be finite and positive')

        error = pose - self.desired_pose
        error[2] = shortest_angle_difference_rad(
            pose[2],
            self.desired_pose[2],
        )
        rotation = _body_to_ned_rotation(pose[2])
        generalized_force = (
            -(rotation.T @ self.kp @ error)
            - self.kd @ velocity
            - rotation.T @ self.ki @ self.integral_error
        )

        reference_error = reference - self.desired_pose
        reference_error[2] = shortest_angle_difference_rad(
            reference[2],
            self.desired_pose[2],
        )
        self.desired_pose += (
            dt * reference_error / self.filter_time_constants
        )
        self.desired_pose[2] = wrap_to_pi(self.desired_pose[2])
        self.integral_error += dt * error
        return generalized_force


def _body_to_ned_rotation(heading):
    cosine = math.cos(float(heading))
    sine = math.sin(float(heading))
    return np.array(
        [
            [cosine, -sine, 0.0],
            [sine, cosine, 0.0],
            [0.0, 0.0, 1.0],
        ]
    )


def _matrix(values, name):
    matrix = np.asarray(values, dtype=float)
    if matrix.shape != (3, 3):
        raise ValueError(f'{name} must have shape (3, 3)')
    if not np.all(np.isfinite(matrix)):
        raise ValueError(f'{name} must contain finite values')
    return matrix.copy()


def _vector(values, name):
    vector = np.asarray(values, dtype=float)
    if vector.shape != (3,):
        raise ValueError(f'{name} must have shape (3,)')
    if not np.all(np.isfinite(vector)):
        raise ValueError(f'{name} must contain finite values')
    return vector.copy()
