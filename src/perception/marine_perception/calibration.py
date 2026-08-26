# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Targetless point-cloud extrinsic-calibration primitives."""

from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class IcpResult:
    """Result of a trimmed point-to-point ICP registration."""

    transform: np.ndarray
    converged: bool
    iterations: int
    rmse: float
    inlier_count: int
    inlier_ratio: float


def pose_vector_to_matrix(pose) -> np.ndarray:
    """Convert XYZ plus a rotation vector into an SE(3) matrix."""
    pose = np.asarray(pose, dtype=np.float64)
    if pose.shape != (6,):
        raise ValueError('pose must have shape (6,)')
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = Rotation.from_rotvec(pose[3:]).as_matrix()
    transform[:3, 3] = pose[:3]
    return transform


def matrix_to_pose_vector(transform) -> np.ndarray:
    """Convert an SE(3) matrix into XYZ plus a rotation vector."""
    transform = _validate_transform(transform)
    return np.concatenate([
        transform[:3, 3],
        Rotation.from_matrix(transform[:3, :3]).as_rotvec(),
    ])


def rpy_transform(xyz, rpy) -> np.ndarray:
    """Construct an SE(3) matrix from XYZ and roll, pitch, yaw."""
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    transform[:3, 3] = np.asarray(xyz, dtype=np.float64)
    return transform


def transform_points(points, transform) -> np.ndarray:
    """Apply a target-from-source transform to N x 3 points."""
    points = _finite_points(points)
    transform = _validate_transform(transform)
    return points @ transform[:3, :3].T + transform[:3, 3]


def invert_transform(transform) -> np.ndarray:
    """Invert an SE(3) transform."""
    transform = _validate_transform(transform)
    inverse = np.eye(4, dtype=np.float64)
    inverse[:3, :3] = transform[:3, :3].T
    inverse[:3, 3] = -inverse[:3, :3] @ transform[:3, 3]
    return inverse


def voxel_downsample(points, voxel_size: float) -> np.ndarray:
    """Return one finite point centroid per voxel."""
    points = _finite_points(points)
    if voxel_size <= 0.0:
        raise ValueError('voxel_size must be positive')
    if points.size == 0:
        return points.copy()
    keys = np.floor(points / voxel_size).astype(np.int64)
    _, inverse = np.unique(keys, axis=0, return_inverse=True)
    sums = np.zeros((inverse.max() + 1, 3), dtype=np.float64)
    counts = np.bincount(inverse)
    np.add.at(sums, inverse, points)
    return sums / counts[:, None]


def trimmed_icp(
    source_points,
    target_points,
    initial_transform=None,
    *,
    max_correspondence_distance: float = 1.0,
    trim_fraction: float = 0.75,
    max_iterations: int = 50,
    translation_tolerance: float = 1e-4,
    rotation_tolerance: float = 1e-4,
    minimum_inliers: int = 20,
) -> IcpResult:
    """Estimate target-from-source using robust trimmed ICP."""
    source = _finite_points(source_points)
    target = _finite_points(target_points)
    if source.shape[0] < minimum_inliers:
        raise ValueError('source cloud has too few finite points')
    if target.shape[0] < minimum_inliers:
        raise ValueError('target cloud has too few finite points')
    if not 0.0 < trim_fraction <= 1.0:
        raise ValueError('trim_fraction must be within (0, 1]')
    if max_correspondence_distance <= 0.0:
        raise ValueError('max_correspondence_distance must be positive')

    transform = (
        np.eye(4, dtype=np.float64)
        if initial_transform is None
        else _validate_transform(initial_transform).copy()
    )
    tree = cKDTree(target)
    previous_rmse = np.inf
    converged = False
    inlier_count = 0
    rmse = np.inf
    iteration = 0

    for iteration in range(1, max_iterations + 1):
        aligned = transform_points(source, transform)
        distances, indices = tree.query(aligned, k=1, workers=-1)
        candidates = np.flatnonzero(
            distances <= max_correspondence_distance
        )
        if candidates.size < minimum_inliers:
            break
        keep_count = min(
            candidates.size,
            max(
                minimum_inliers,
                int(np.floor(candidates.size * trim_fraction)),
            ),
        )
        order = np.argpartition(distances[candidates], keep_count - 1)
        selected = candidates[order[:keep_count]]
        incremental = _best_fit_transform(
            aligned[selected],
            target[indices[selected]],
        )
        transform = incremental @ transform
        inlier_count = int(selected.size)
        rmse = float(np.sqrt(np.mean(np.square(distances[selected]))))
        translation_step = float(np.linalg.norm(incremental[:3, 3]))
        rotation_step = float(np.linalg.norm(
            Rotation.from_matrix(incremental[:3, :3]).as_rotvec()
        ))
        if (
            translation_step < translation_tolerance
            and rotation_step < rotation_tolerance
        ) or abs(previous_rmse - rmse) < 1e-7:
            converged = True
            break
        previous_rmse = rmse

    return IcpResult(
        transform=transform,
        converged=converged,
        iterations=iteration,
        rmse=rmse,
        inlier_count=inlier_count,
        inlier_ratio=float(inlier_count / source.shape[0]),
    )


def paired_camera_transform(body_from_lidar, lidar_from_camera) -> np.ndarray:
    """Propagate a LiDAR estimate through a known camera pairing."""
    return (
        _validate_transform(body_from_lidar)
        @ _validate_transform(lidar_from_camera)
    )


def transform_error(estimate, truth) -> tuple[float, float]:
    """Return translation error in metres and rotation error in radians."""
    error = invert_transform(truth) @ _validate_transform(estimate)
    translation_error = float(np.linalg.norm(error[:3, 3]))
    rotation_error = float(np.linalg.norm(
        Rotation.from_matrix(error[:3, :3]).as_rotvec()
    ))
    return translation_error, rotation_error


def _best_fit_transform(source: np.ndarray, target: np.ndarray) -> np.ndarray:
    if source.shape != target.shape or source.ndim != 2:
        raise ValueError('correspondences must have equal shape (N, 3)')
    if source.shape[1] != 3:
        raise ValueError('correspondences must have equal shape (N, 3)')
    source_centroid = np.mean(source, axis=0)
    target_centroid = np.mean(target, axis=0)
    covariance = (
        (source - source_centroid).T @ (target - target_centroid)
    )
    u_matrix, _, vt_matrix = np.linalg.svd(covariance)
    rotation = vt_matrix.T @ u_matrix.T
    if np.linalg.det(rotation) < 0.0:
        vt_matrix[-1, :] *= -1.0
        rotation = vt_matrix.T @ u_matrix.T
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = rotation
    transform[:3, 3] = target_centroid - rotation @ source_centroid
    return transform


def _finite_points(points) -> np.ndarray:
    points = np.asarray(points, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError('points must have shape (N, 3)')
    return points[np.all(np.isfinite(points), axis=1)]


def _validate_transform(transform) -> np.ndarray:
    transform = np.asarray(transform, dtype=np.float64)
    if transform.shape != (4, 4):
        raise ValueError('transform must have shape (4, 4)')
    if not np.all(np.isfinite(transform)):
        raise ValueError('transform contains non-finite values')
    if not np.allclose(transform[3], [0.0, 0.0, 0.0, 1.0]):
        raise ValueError('transform has an invalid homogeneous last row')
    return transform
