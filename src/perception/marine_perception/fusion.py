# Copyright 2026 WangHR
# Licensed under the MIT License.

"""ROS-independent image-detection and point-cloud association."""

from collections import defaultdict
from dataclasses import dataclass

from marine_perception.observation import ObservationMedium
from marine_perception.observation import SensorSource
import numpy as np


@dataclass(frozen=True)
class ImageDetection:
    """Describe one classified image bounding box."""

    class_name: str
    confidence: float
    center_x: float
    center_y: float
    width: float
    height: float


@dataclass(frozen=True)
class FusedDetection:
    """Describe an untracked 3D obstacle measurement."""

    class_name: str
    confidence: float
    position_m: tuple[float, float, float]
    size_m: tuple[float, float, float]
    source_mask: SensorSource
    medium: ObservationMedium


@dataclass(frozen=True)
class PointFilter:
    """Bound plausible obstacle returns and optionally remove own-ship hits."""

    minimum_z: float = -1.0
    maximum_z: float = 8.0
    minimum_range: float = 0.5
    maximum_range: float = 120.0
    self_bounds: tuple[float, float, float, float, float, float] | None = None

    def mask(self, base_points) -> np.ndarray:
        """Return a boolean mask for valid obstacle points."""
        points = _points(base_points, 'base_points')
        planar_range = np.linalg.norm(points[:, :2], axis=1)
        valid = (
            np.isfinite(points).all(axis=1)
            & (points[:, 2] >= self.minimum_z)
            & (points[:, 2] <= self.maximum_z)
            & (planar_range >= self.minimum_range)
            & (planar_range <= self.maximum_range)
        )
        if self.self_bounds is None:
            return valid
        x_min, x_max, y_min, y_max, z_min, z_max = self.self_bounds
        inside_ship = (
            (points[:, 0] >= x_min)
            & (points[:, 0] <= x_max)
            & (points[:, 1] >= y_min)
            & (points[:, 1] <= y_max)
            & (points[:, 2] >= z_min)
            & (points[:, 2] <= z_max)
        )
        return valid & ~inside_ship


def _points(values, name: str) -> np.ndarray:
    points = np.asarray(values, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError(f'{name} must have shape (N, 3)')
    return points


def nearest_spatial_cluster(
    point_indices,
    base_points,
    point_depths,
    *,
    tolerance: float = 0.65,
    minimum_points: int = 3,
) -> np.ndarray:
    """Select the nearest connected 3D component among candidate points."""
    indices = np.asarray(point_indices, dtype=np.int64)
    points = _points(base_points, 'base_points')
    depths = np.asarray(point_depths, dtype=np.float64)
    required = max(1, int(minimum_points))
    if tolerance <= 0.0:
        raise ValueError('tolerance must be positive')
    if indices.size < required:
        return np.empty((0,), dtype=np.int64)

    candidates = points[indices]
    voxel_coordinates = np.floor(candidates / tolerance).astype(np.int64)
    voxel_map = defaultdict(list)
    for local_index, coordinate in enumerate(voxel_coordinates):
        voxel_map[tuple(coordinate)].append(local_index)

    neighbour_offsets = [
        (x_value, y_value, z_value)
        for x_value in (-1, 0, 1)
        for y_value in (-1, 0, 1)
        for z_value in (-1, 0, 1)
    ]
    tolerance_squared = tolerance ** 2
    visited = np.zeros(indices.size, dtype=bool)
    clusters = []
    for seed in range(indices.size):
        if visited[seed]:
            continue
        visited[seed] = True
        queue = [seed]
        component = []
        while queue:
            current = queue.pop()
            component.append(current)
            for offset in neighbour_offsets:
                neighbour_voxel = tuple(
                    voxel_coordinates[current] + np.asarray(offset)
                )
                for candidate in voxel_map.get(neighbour_voxel, []):
                    if visited[candidate]:
                        continue
                    delta = candidates[candidate] - candidates[current]
                    if float(delta @ delta) <= tolerance_squared:
                        visited[candidate] = True
                        queue.append(candidate)
        if len(component) >= required:
            clusters.append(np.asarray(component, dtype=np.int64))

    if not clusters:
        return np.empty((0,), dtype=np.int64)
    best = min(
        clusters,
        key=lambda component: (
            float(np.median(depths[indices[component]])),
            -component.size,
        ),
    )
    return indices[best]


def fuse_image_lidar(
    detections,
    camera_points,
    base_points,
    pixel_u,
    pixel_v,
    projection_valid,
    sensor_origin_m,
    *,
    box_shrink_ratio: float = 0.65,
    minimum_points: int = 3,
    cluster_tolerance: float = 0.65,
    minimum_cluster_points: int = 3,
    class_minimum_points: dict[str, int] | None = None,
    class_center_offsets: dict[str, float] | None = None,
) -> list[FusedDetection]:
    """Associate projected LiDAR points with classified image boxes."""
    camera_points = _points(camera_points, 'camera_points')
    base_points = _points(base_points, 'base_points')
    if camera_points.shape != base_points.shape:
        raise ValueError('camera_points and base_points must have equal shape')
    pixel_u = np.asarray(pixel_u, dtype=np.float64)
    pixel_v = np.asarray(pixel_v, dtype=np.float64)
    valid = np.asarray(projection_valid, dtype=bool)
    if pixel_u.shape != (len(base_points),) or pixel_v.shape != pixel_u.shape:
        raise ValueError('projected pixel arrays must match point count')
    if valid.shape != pixel_u.shape:
        raise ValueError('projection_valid must match point count')

    sensor_origin = np.asarray(sensor_origin_m, dtype=np.float64)
    if sensor_origin.shape != (3,):
        raise ValueError('sensor_origin_m must have shape (3,)')
    class_minimum_points = class_minimum_points or {}
    class_center_offsets = class_center_offsets or {}
    fused = []
    for detection in detections:
        class_name = str(detection.class_name).strip().lower()
        required = max(
            1,
            int(class_minimum_points.get(class_name, minimum_points)),
        )
        half_width = detection.width * box_shrink_ratio * 0.5
        half_height = detection.height * box_shrink_ratio * 0.5
        inside = (
            valid
            & (pixel_u >= detection.center_x - half_width)
            & (pixel_u <= detection.center_x + half_width)
            & (pixel_v >= detection.center_y - half_height)
            & (pixel_v <= detection.center_y + half_height)
        )
        indices = np.flatnonzero(inside)
        if indices.size < required:
            continue
        selected = nearest_spatial_cluster(
            indices,
            base_points,
            camera_points[:, 2],
            tolerance=cluster_tolerance,
            minimum_points=max(
                1,
                min(minimum_cluster_points, required),
            ),
        )
        if selected.size == 0:
            continue

        selected_points = base_points[selected]
        position = np.median(selected_points, axis=0)
        offset = max(0.0, float(class_center_offsets.get(class_name, 0.0)))
        direction = position - sensor_origin
        direction_norm = float(np.linalg.norm(direction))
        if direction_norm > 1e-9 and offset > 0.0:
            position = position + direction / direction_norm * offset
        size = np.ptp(selected_points, axis=0) if selected.size > 1 else np.zeros(3)
        fused.append(FusedDetection(
            class_name=class_name,
            confidence=float(np.clip(detection.confidence, 0.0, 1.0)),
            position_m=tuple(float(value) for value in position),
            size_m=tuple(float(value) for value in size),
            source_mask=SensorSource.CAMERA | SensorSource.LIDAR,
            medium=ObservationMedium.SURFACE,
        ))
    return fused
