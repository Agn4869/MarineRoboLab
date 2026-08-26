# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for ROS-independent camera projection."""

from marine_perception.projection import CameraIntrinsics
from marine_perception.projection import pixel_to_camera_ray
from marine_perception.projection import project_pinhole
from marine_perception.projection import project_wide_angle
from marine_perception.projection import WideAngleModel
import numpy as np


def make_intrinsics():
    """Return a small calibrated image."""
    return CameraIntrinsics(
        width=640,
        height=480,
        matrix=(
            200.0, 0.0, 320.0,
            0.0, 200.0, 240.0,
            0.0, 0.0, 1.0,
        ),
    )


def test_pinhole_projects_optical_axis_to_principal_point():
    pixels_u, pixels_v, valid = project_pinhole(
        np.array([[0.0, 0.0, 10.0]]),
        make_intrinsics(),
    )

    assert valid.tolist() == [True]
    assert np.allclose([pixels_u[0], pixels_v[0]], [320.0, 240.0])


def test_gazebo_wide_angle_round_trip_recovers_ray():
    model = WideAngleModel()
    points = np.array([[2.0, 1.0, 5.0]])
    pixels_u, pixels_v, valid = project_wide_angle(
        points,
        make_intrinsics(),
        model,
    )
    recovered = pixel_to_camera_ray(
        pixels_u[0],
        pixels_v[0],
        make_intrinsics(),
        'gazebo_custom',
        model,
    )

    expected = points[0] / np.linalg.norm(points[0])
    assert valid.tolist() == [True]
    assert np.allclose(recovered, expected, atol=1e-6)
