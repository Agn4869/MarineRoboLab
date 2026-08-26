# Copyright 2026 WangHR
# Licensed under the MIT License.

"""ROS-independent camera projection primitives."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class CameraIntrinsics:
    """Describe one calibrated image without depending on CameraInfo."""

    width: int
    height: int
    matrix: tuple[float, ...]
    reference_width: float = 0.0
    reference_height: float = 0.0

    def camera_matrix(self) -> np.ndarray:
        """Return a validated and resolution-adjusted 3x3 matrix."""
        if self.width <= 0 or self.height <= 0:
            raise ValueError('image dimensions must be positive')
        matrix = np.asarray(self.matrix, dtype=np.float64)
        if matrix.shape != (9,) or not np.all(np.isfinite(matrix)):
            raise ValueError('matrix must contain nine finite values')
        matrix = matrix.reshape((3, 3)).copy()
        if self.reference_width > 0.0:
            scale_x = self.width / self.reference_width
            matrix[0, 0] *= scale_x
            matrix[0, 2] *= scale_x
        if self.reference_height > 0.0:
            scale_y = self.height / self.reference_height
            matrix[1, 1] *= scale_y
            matrix[1, 2] *= scale_y
        if matrix[0, 0] <= 0.0 or matrix[1, 1] <= 0.0:
            raise ValueError('camera focal lengths must be positive')
        return matrix


@dataclass(frozen=True)
class WideAngleModel:
    """Describe Gazebo CameraLens' radial projection."""

    horizontal_fov: float = 3.054
    c1: float = 1.05
    c2: float = 4.0
    c3: float = 0.0
    focal_scale: float = 1.0
    function: str = 'tan'
    scale_to_hfov: bool = True

    def __post_init__(self) -> None:
        """Reject invalid lens configurations."""
        if not 0.0 < self.horizontal_fov < 2.0 * math.pi:
            raise ValueError('horizontal_fov must be within (0, 2*pi)')
        if self.c2 == 0.0:
            raise ValueError('c2 must be non-zero')
        if self.function not in ('tan', 'sin', 'identity', 'linear'):
            raise ValueError(f'unsupported wide-angle function: {self.function}')


def _finite_points(points) -> np.ndarray:
    points = np.asarray(points, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError('points must have shape (N, 3)')
    return points


def _mapping(angles: np.ndarray, model: WideAngleModel) -> np.ndarray:
    arguments = angles / model.c2 + model.c3
    if model.function == 'tan':
        return np.tan(arguments)
    if model.function == 'sin':
        return np.sin(arguments)
    return arguments


def project_pinhole(
    camera_points,
    intrinsics: CameraIntrinsics,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Project optical-frame XYZ points with a pinhole model."""
    points = _finite_points(camera_points)
    matrix = intrinsics.camera_matrix()
    depth = points[:, 2]
    valid = np.isfinite(points).all(axis=1) & (depth > 0.01)
    pixel_u = np.full(depth.shape, np.nan, dtype=np.float64)
    pixel_v = np.full(depth.shape, np.nan, dtype=np.float64)
    pixel_u[valid] = (
        matrix[0, 0] * points[valid, 0] / depth[valid] + matrix[0, 2]
    )
    pixel_v[valid] = (
        matrix[1, 1] * points[valid, 1] / depth[valid] + matrix[1, 2]
    )
    return pixel_u, pixel_v, valid


def project_wide_angle(
    camera_points,
    intrinsics: CameraIntrinsics,
    model: WideAngleModel,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Project optical-frame XYZ with Gazebo's custom lens model."""
    points = _finite_points(camera_points)
    x_values, y_values, z_values = points.T
    radial_distance = np.hypot(x_values, y_values)
    theta = np.arctan2(radial_distance, z_values)
    half_hfov = model.horizontal_fov * 0.5

    if model.scale_to_hfov:
        edge_mapping = float(_mapping(np.array([half_hfov]), model)[0])
        if abs(edge_mapping) < 1e-9:
            raise ValueError('wide-angle HFOV mapping is zero')
        radial_scale = 1.0 / edge_mapping
    else:
        radial_scale = model.c1 * model.focal_scale

    normalized_radius = radial_scale * _mapping(theta, model)
    center_x = intrinsics.width * 0.5
    center_y = intrinsics.height * 0.5
    pixel_radius_scale = intrinsics.width * 0.5
    pixel_u = np.full(theta.shape, center_x, dtype=np.float64)
    pixel_v = np.full(theta.shape, center_y, dtype=np.float64)
    off_axis = radial_distance > 1e-9
    pixel_u[off_axis] += (
        pixel_radius_scale
        * normalized_radius[off_axis]
        * x_values[off_axis]
        / radial_distance[off_axis]
    )
    pixel_v[off_axis] += (
        pixel_radius_scale
        * normalized_radius[off_axis]
        * y_values[off_axis]
        / radial_distance[off_axis]
    )
    valid = (
        np.isfinite(points).all(axis=1)
        & np.isfinite(pixel_u)
        & np.isfinite(pixel_v)
        & (theta <= half_hfov + 1e-9)
    )
    return pixel_u, pixel_v, valid


def project_points(
    camera_points,
    intrinsics: CameraIntrinsics,
    model_name: str = 'pinhole',
    wide_angle: WideAngleModel | None = None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Project points using the selected camera model."""
    normalized_name = str(model_name).strip().lower()
    if normalized_name in ('pinhole', 'camera_info'):
        return project_pinhole(camera_points, intrinsics)
    if normalized_name in ('gazebo_custom', 'wide_angle', 'fisheye'):
        return project_wide_angle(
            camera_points,
            intrinsics,
            wide_angle or WideAngleModel(),
        )
    raise ValueError(f'unsupported projection model: {model_name}')


def pixel_to_camera_ray(
    pixel_u: float,
    pixel_v: float,
    intrinsics: CameraIntrinsics,
    model_name: str = 'pinhole',
    wide_angle: WideAngleModel | None = None,
) -> np.ndarray:
    """Invert a pixel into a unit optical-frame ray."""
    normalized_name = str(model_name).strip().lower()
    if normalized_name in ('pinhole', 'camera_info'):
        matrix = intrinsics.camera_matrix()
        ray = np.array([
            (pixel_u - matrix[0, 2]) / matrix[0, 0],
            (pixel_v - matrix[1, 2]) / matrix[1, 1],
            1.0,
        ])
    elif normalized_name in ('gazebo_custom', 'wide_angle', 'fisheye'):
        model = wide_angle or WideAngleModel()
        center_x = intrinsics.width * 0.5
        center_y = intrinsics.height * 0.5
        radius_scale = intrinsics.width * 0.5
        normalized_x = (pixel_u - center_x) / radius_scale
        normalized_y = (pixel_v - center_y) / radius_scale
        normalized_radius = float(np.hypot(normalized_x, normalized_y))
        half_hfov = model.horizontal_fov * 0.5
        if model.scale_to_hfov:
            edge_mapping = float(_mapping(np.array([half_hfov]), model)[0])
            radial_scale = 1.0 / edge_mapping
        else:
            radial_scale = model.c1 * model.focal_scale
        mapped_angle = normalized_radius / radial_scale
        if model.function == 'tan':
            argument = np.arctan(mapped_angle)
        elif model.function == 'sin':
            argument = np.arcsin(np.clip(mapped_angle, -1.0, 1.0))
        else:
            argument = mapped_angle
        theta = float(np.clip(model.c2 * (argument - model.c3), 0.0, half_hfov))
        if normalized_radius <= 1e-12:
            ray = np.array([0.0, 0.0, 1.0])
        else:
            ray = np.array([
                np.sin(theta) * normalized_x / normalized_radius,
                np.sin(theta) * normalized_y / normalized_radius,
                np.cos(theta),
            ])
    else:
        raise ValueError(f'unsupported projection model: {model_name}')

    norm = float(np.linalg.norm(ray))
    if not np.isfinite(ray).all() or norm <= 1e-12:
        raise ValueError('pixel inverse projection produced an invalid ray')
    return ray / norm


def ray_plane_intersection(
    origin,
    direction,
    plane_normal,
    plane_offset: float,
    minimum_plane_dot: float = 0.02,
) -> np.ndarray | None:
    """Return a forward ray-plane intersection when well-conditioned."""
    origin = np.asarray(origin, dtype=np.float64)
    direction = np.asarray(direction, dtype=np.float64)
    normal = np.asarray(plane_normal, dtype=np.float64)
    denominator = float(np.dot(normal, direction))
    if abs(denominator) < minimum_plane_dot:
        return None
    distance = -(float(np.dot(normal, origin)) + plane_offset) / denominator
    if not np.isfinite(distance) or distance <= 0.0:
        return None
    intersection = origin + distance * direction
    return intersection if np.isfinite(intersection).all() else None
