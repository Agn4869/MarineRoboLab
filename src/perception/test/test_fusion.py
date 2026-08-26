# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for camera and LiDAR measurement fusion."""

from marine_perception.fusion import fuse_image_lidar
from marine_perception.fusion import ImageDetection
from marine_perception.observation import SensorSource
import numpy as np


def test_fusion_selects_nearest_cluster_inside_detection():
    base_points = np.array([
        [5.0, 0.0, 0.5],
        [5.1, 0.1, 0.5],
        [4.9, -0.1, 0.5],
        [12.0, 0.0, 0.5],
        [12.1, 0.1, 0.5],
        [11.9, -0.1, 0.5],
    ])
    camera_points = np.column_stack([
        np.zeros(6),
        np.zeros(6),
        base_points[:, 0],
    ])
    detection = ImageDetection('boat', 0.9, 320.0, 240.0, 100.0, 100.0)
    fused = fuse_image_lidar(
        [detection],
        camera_points,
        base_points,
        np.full(6, 320.0),
        np.full(6, 240.0),
        np.ones(6, dtype=bool),
        np.zeros(3),
        cluster_tolerance=0.5,
    )

    assert len(fused) == 1
    assert np.isclose(fused[0].position_m[0], 5.0)
    assert fused[0].source_mask & SensorSource.CAMERA
    assert fused[0].source_mask & SensorSource.LIDAR


def test_buoy_can_use_one_sparse_lidar_return():
    detection = ImageDetection('buoy', 0.8, 100.0, 100.0, 20.0, 20.0)
    fused = fuse_image_lidar(
        [detection],
        np.array([[0.0, 0.0, 10.0]]),
        np.array([[10.0, 0.0, 0.4]]),
        np.array([100.0]),
        np.array([100.0]),
        np.array([True]),
        np.zeros(3),
        class_minimum_points={'buoy': 1},
    )

    assert len(fused) == 1
    assert fused[0].class_name == 'buoy'
