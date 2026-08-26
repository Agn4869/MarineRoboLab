# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for ROS odometry to MQTT 0411 conversion."""

import math

from nav_msgs.msg import Odometry
import pytest

from simulation.core.geodesy import GeodeticOrigin
from simulation.nodes.mqtt_legacy_telemetry_reporter_node import (
    telemetry_from_odometry,
)


def test_eastbound_odometry_becomes_compass_0411_telemetry():
    message = Odometry()
    message.pose.pose.position.x = 10.0
    message.pose.pose.position.y = 20.0
    message.pose.pose.orientation.w = 1.0
    message.twist.twist.linear.x = 2.0

    telemetry = telemetry_from_odometry(
        message,
        GeodeticOrigin(22.0, 113.0),
    )

    assert telemetry.heading == pytest.approx(90.0)
    assert telemetry.course == pytest.approx(90.0)
    assert telemetry.speed == pytest.approx(2.0)
    assert telemetry.eastSpeed == pytest.approx(2.0)
    assert telemetry.northSpeed == pytest.approx(0.0)
    assert telemetry.latitude > 22.0
    assert telemetry.longitude > 113.0


def test_northbound_body_velocity_is_rotated_to_world_frame():
    message = Odometry()
    yaw = math.pi * 0.5
    message.pose.pose.orientation.z = math.sin(yaw * 0.5)
    message.pose.pose.orientation.w = math.cos(yaw * 0.5)
    message.twist.twist.linear.x = 1.5

    telemetry = telemetry_from_odometry(
        message,
        GeodeticOrigin(22.0, 113.0),
    )

    assert telemetry.heading == 0.0
    assert telemetry.course == 0.0
    assert telemetry.eastSpeed == 0.0
    assert telemetry.northSpeed == pytest.approx(1.5)
