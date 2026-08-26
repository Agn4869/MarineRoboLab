# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for control levels, missions, diagnostics and telemetry."""

import json
import math
import socket

import numpy as np
import pytest

from simulation.communication.mqtt import MQTTConfig, MQTTPublisher
from simulation.communication.telemetry import CompositePublisher
from simulation.communication.udp import UDPConfig, UDPJsonPublisher
from simulation.control.command_levels import (
    CommandLevel,
    DepthReference,
    SpeedHeadingReference,
)
from simulation.control.mini_asv_autopilot import (
    MiniASVSpeedHeadingController,
)
from simulation.core.mission import (
    MissionLifecycle,
    TerminationReason,
)
from simulation.diagnostics.path_following import (
    summarize_path_following,
)
from simulation.environment.current import ConstantCurrentNED
from simulation.environment.relative_motion import (
    calculate_relative_motion,
)


def test_command_levels_keep_motion_and_actuator_layers_separate():
    """Common references should coexist with model-specific commands."""
    reference = SpeedHeadingReference(
        desired_speed_m_s=1.2,
        desired_heading_rad=0.3,
    )
    controller = MiniASVSpeedHeadingController()

    command = controller.update(
        reference=reference,
        measured_heading_rad=0.0,
        velocity_frd=np.array([0.4, 0.0, 0.0]),
        dt=0.1,
    )

    assert CommandLevel.SPEED_HEADING.value == 'speed_heading'
    assert command.rudder_angle_rad > 0.0
    assert 0.0 <= command.propeller_speed_rpm <= 25.0


def test_depth_reference_keeps_planning_above_actuator_control():
    """Depth planning should expose a reference rather than an actuator."""
    reference = DepthReference(
        desired_depth_m=3.0,
        desired_depth_rate_m_s=0.2,
    )

    assert CommandLevel.DEPTH_REFERENCE.value == 'depth_reference'
    assert reference.desired_depth_m == pytest.approx(3.0)
    assert reference.desired_depth_rate_m_s == pytest.approx(0.2)


def test_mission_lifecycle_distinguishes_completion_and_timeout():
    """Mission completion should win before the configured timeout."""
    lifecycle = MissionLifecycle(max_duration_s=10.0)

    assert lifecycle.evaluate(5.0, 50) is None
    completed = lifecycle.evaluate(6.0, 60, completed=True)
    timeout = lifecycle.evaluate(10.0, 100)

    assert completed.reason is TerminationReason.COMPLETED
    assert timeout.reason is TerminationReason.TIMEOUT


def test_relative_motion_distinguishes_heading_course_and_sideslip():
    """Eastward current should shift course away from north heading."""
    current = ConstantCurrentNED(
        speed_m_s=1.0,
        direction_heading_rad=math.pi / 2.0,
    )
    motion = calculate_relative_motion(
        velocity_frd=np.array([1.0, 0.0, 0.0]),
        heading_rad=0.0,
        current=current,
    )

    np.testing.assert_allclose(
        motion.ground_velocity_ned,
        np.array([1.0, 1.0]),
    )
    assert motion.course_rad == pytest.approx(math.pi / 4.0)
    assert motion.sideslip_rad == pytest.approx(math.pi / 4.0)


def test_path_following_diagnostics_reports_saturation_and_timeout():
    """Diagnostics should flag excessive rudder use and no completion."""
    result = {
        'time_s': np.array([0.0, 0.1, 0.2]),
        'velocity_frd': np.zeros((3, 3)),
        'cross_track_error_m': np.array([0.0, 9.0, 1.0]),
        'rudder_angle_rad': np.deg2rad([20.0, 20.0, 0.0]),
        'finished': False,
        'termination_reason': 'timeout',
    }

    diagnostics = summarize_path_following(
        result,
        rudder_limit_rad=math.radians(20.0),
    )
    codes = {
        finding['code']
        for finding in diagnostics['findings']
    }

    assert {'cross_track', 'rudder_saturation', 'not_finished'} <= codes


def test_udp_publisher_sends_one_json_datagram():
    """UDP telemetry should preserve topic and payload."""
    receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    receiver.bind(('127.0.0.1', 0))
    receiver.settimeout(1.0)
    publisher = None
    try:
        host, port = receiver.getsockname()
        publisher = UDPJsonPublisher(UDPConfig(
            enabled=True,
            host=host,
            port=port,
            vessel_id='boat_1',
        ))
        publisher.connect()
        publisher.publish_state({'north_m': 1.0})
        data, _ = receiver.recvfrom(4096)
    finally:
        if publisher is not None:
            publisher.close()
        receiver.close()

    packet = json.loads(data.decode('utf-8'))
    assert packet['topic'] == 'marine/boat_1/state'
    assert packet['payload']['north_m'] == pytest.approx(1.0)


def test_mqtt_and_composite_publishers_work_offline():
    """Optional MQTT should record messages without a broker."""
    first = MQTTPublisher(MQTTConfig(dry_run=True))
    second = MQTTPublisher(MQTTConfig(dry_run=True, vessel_id='boat_2'))
    composite = CompositePublisher([first, second])

    composite.connect()
    composite.publish_control({'rudder_rad': 0.1})
    composite.close()

    assert len(composite.messages) == 2
