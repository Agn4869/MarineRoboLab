# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for signal tracing, environment wiring and migrated vessels."""

import json
import math
import socket

import numpy as np

from simulation.communication.json_rpc import (
    JsonRpcConfig,
    JsonRpcServer,
)
from simulation.control.supply_allocation import SupplyControlAllocator
from simulation.core.simulator_3dof import (
    PlanarSimulator3DOF,
    SimulationState3DOF,
)
from simulation.core.trace import SignalTrace
from simulation.dynamics.frigate_norrbin_3dof import (
    FrigateNorrbin3DOF,
    FrigateRudderCommand,
)
from simulation.dynamics.supply_vessel_3dof import (
    SupplyThrusterCommand,
    SupplyVessel3DOF,
)
from simulation.dynamics.tanker_3dof import (
    Tanker3DOF,
    TankerRudderCommand,
)
from simulation.environment.current import ConstantCurrentNED
from simulation.environment.disturbance import (
    AccelerationDisturbance3DOF,
)


class _ZeroAccelerationModel:
    """Return zero acceleration for environment-only step tests."""

    def acceleration(self, velocity_frd, command):
        """Return a zero FRD acceleration vector."""
        return np.zeros(3)


class _RpcEchoController:
    """Provide one deterministic method for adapter testing."""

    def handle_rpc(self, method, params=None):
        """Echo the requested method and parameters."""
        return {'method': method, 'params': params or {}}


def test_signal_trace_exposes_named_intermediate_series():
    """Recorded signals should be retrievable by their original names."""
    trace = SignalTrace()
    value = np.array([1.0, 2.0, 3.0])

    trace.record(time_s=0.0, acceleration_frd=value)
    value[0] = 99.0

    assert trace.names == ('time_s', 'acceleration_frd')
    np.testing.assert_allclose(trace.series('time_s'), np.array([0.0]))
    np.testing.assert_allclose(
        trace.series('acceleration_frd'),
        np.array([[1.0, 2.0, 3.0]]),
    )


def test_observed_step_exposes_current_course_beta_and_disturbance():
    """One step should expose Simulink-like intermediate signals."""
    simulator = PlanarSimulator3DOF(_ZeroAccelerationModel())
    state = SimulationState3DOF(
        pose_ned=np.zeros(3),
        velocity_frd=np.array([1.0, 0.0, 0.0]),
    )
    current = ConstantCurrentNED(
        speed_m_s=1.0,
        direction_heading_rad=math.pi / 2.0,
    )
    disturbance = AccelerationDisturbance3DOF(yaw_rad_s2=0.2)

    result = simulator.step_observed(
        state,
        command=object(),
        dt=0.5,
        current=current,
        acceleration_disturbance=disturbance,
    )

    np.testing.assert_allclose(
        result.ground_velocity_ned,
        np.array([1.0, 1.0]),
    )
    assert math.isclose(
        result.course_rad,
        math.pi / 4.0,
        abs_tol=1e-12,
    )
    assert math.isclose(
        result.sideslip_rad,
        math.pi / 4.0,
        abs_tol=1e-12,
    )
    np.testing.assert_allclose(
        result.state.pose_ned,
        np.array([0.5, 0.5, 0.0]),
    )
    np.testing.assert_allclose(
        result.state.velocity_frd,
        np.array([1.0, 0.0, 0.1]),
    )


def test_frigate_matches_python_vehicle_simulator_reference():
    """The adapted frigate yaw derivative should match PVS."""
    acceleration = FrigateNorrbin3DOF(6.0).acceleration(
        np.array([6.0, 0.0, 0.01]),
        FrigateRudderCommand(0.1),
    )
    np.testing.assert_allclose(
        acceleration,
        np.array([0.0, 0.0, -0.00010002]),
        rtol=1e-7,
        atol=1e-12,
    )


def test_tanker_matches_python_vehicle_simulator_reference():
    """The adapted tanker derivative should match PVS at one state."""
    acceleration = Tanker3DOF(30.0).acceleration(
        np.array([4.8, 0.2, 0.01]),
        TankerRudderCommand(0.1, 80.0),
    )
    np.testing.assert_allclose(
        acceleration,
        np.array([
            0.0115680978663206,
            -0.0088306228109976,
            -0.0005249729806449,
        ]),
        rtol=1e-12,
        atol=1e-12,
    )


def test_supply_vessel_matches_reference_and_allocator_round_trips():
    """Supply dynamics and six-thruster allocation should remain usable."""
    model = SupplyVessel3DOF()
    acceleration = model.acceleration(
        np.array([0.2, -0.1, 0.01]),
        SupplyThrusterCommand((50, -20, 30, -10, 100, 90)),
    )
    np.testing.assert_allclose(
        acceleration,
        np.array([
            0.0812053972733106,
            0.0020526497622944,
            -0.0009351561585010,
        ]),
        rtol=1e-12,
        atol=1e-12,
    )

    desired_force = np.array([1000.0, -500.0, 200.0])
    command = SupplyControlAllocator(model).allocate(desired_force)
    rpm = np.asarray(command.thruster_rpm)
    reconstructed = model.configuration_matrix @ (np.abs(rpm) * rpm)
    np.testing.assert_allclose(reconstructed, desired_force, atol=1e-9)


def test_json_rpc_adapter_serves_non_ros_clients_on_localhost():
    """A line-delimited JSON request should return one RPC response."""
    server = JsonRpcServer(
        JsonRpcConfig(enabled=True, port=0),
        _RpcEchoController(),
    )
    server.start()
    try:
        with socket.create_connection(server.address, timeout=1.0) as client:
            request = {
                'jsonrpc': '2.0',
                'id': 7,
                'method': 'set_current',
                'params': {'speed_m_s': 0.2},
            }
            client.sendall(
                (json.dumps(request) + '\n').encode('utf-8')
            )
            response = json.loads(client.makefile().readline())
    finally:
        server.close()

    assert response['id'] == 7
    assert response['result'] == {
        'method': 'set_current',
        'params': {'speed_m_s': 0.2},
    }
