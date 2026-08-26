# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for targetless extrinsic calibration primitives."""

from marine_perception.calibration import invert_transform
from marine_perception.calibration import rpy_transform
from marine_perception.calibration import transform_error
from marine_perception.calibration import transform_points
from marine_perception.calibration import trimmed_icp
from marine_perception.calibration import voxel_downsample
import numpy as np


def test_trimmed_icp_recovers_small_rigid_transform():
    rng = np.random.default_rng(4)
    target = rng.uniform([-2.0, -2.0, -1.0], [2.0, 2.0, 1.0], (300, 3))
    truth = rpy_transform([0.2, -0.1, 0.05], [0.02, -0.03, 0.01])
    source = transform_points(target, invert_transform(truth))
    estimate = trimmed_icp(
        source,
        target,
        max_correspondence_distance=0.6,
        minimum_inliers=100,
    )
    translation_error, rotation_error = transform_error(
        estimate.transform,
        truth,
    )

    assert estimate.converged
    assert translation_error < 0.01
    assert rotation_error < 0.01


def test_voxel_downsample_removes_non_finite_points():
    points = np.array([
        [0.01, 0.01, 0.01],
        [0.09, 0.09, 0.09],
        [0.21, 0.01, 0.01],
        [np.nan, 0.0, 0.0],
    ])

    assert voxel_downsample(points, 0.1).shape == (2, 3)
