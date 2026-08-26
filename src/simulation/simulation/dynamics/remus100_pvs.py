# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Optional stateful adapter for the PVS REMUS100 6DOF model."""

import math

import numpy as np

from simulation.core.angles import wrap_to_pi


class Remus100PVSModel:
    """Own one PVS REMUS100 state and its lower-level controller."""

    def __init__(
        self,
        *,
        step_s=0.05,
        control_mode='Ssurface_nref_nv',
        yaw_gains=(2.0, 1.0, 0.01),
        depth_gains=(1.0, 1.0, 0.01),
    ):
        """Load the optional PVS fork and validate integration settings."""
        if not math.isfinite(float(step_s)) or step_s <= 0.0:
            raise ValueError('step_s must be finite and positive')
        if not isinstance(control_mode, str) or not control_mode:
            raise ValueError('control_mode must be a non-empty string')
        self.yaw_gains = _validate_gains(yaw_gains, 'yaw_gains')
        self.depth_gains = _validate_gains(
            depth_gains,
            'depth_gains',
        )
        try:
            from python_vehicle_simulator.lib.gnc import attitudeEuler
            from python_vehicle_simulator.vehicles.remus100 import remus100
        except ImportError as error:
            raise RuntimeError(
                'REMUS100 requires the AUV-RSControl PVS package'
            ) from error
        self.step_s = float(step_s)
        self.control_mode = control_mode
        self._attitude_euler = attitudeEuler
        self._vehicle_type = remus100
        self._initialized = False

    def reset(self, position_m, heading_rad, *, propeller_rpm=760.0):
        """Reset position, attitude, velocity and actuator states."""
        position = _finite_vector(position_m, 3, 'position_m')
        heading = float(heading_rad)
        rpm = float(propeller_rpm)
        if not math.isfinite(heading):
            raise ValueError('heading_rad must be finite')
        if not math.isfinite(rpm) or rpm < 0.0:
            raise ValueError('propeller_rpm must be finite and non-negative')
        self._vehicle = self._vehicle_type(
            'depthHeadingAutopilot',
            position[2],
            math.degrees(heading),
            rpm,
            0.0,
            0.0,
        )
        self._attitude = np.zeros(6, dtype=float)
        self._attitude[:3] = position
        self._attitude[5] = heading
        self._velocity = self._vehicle.nu.copy()
        self._actuators = self._vehicle.u_actual.copy()
        self.last_command = np.zeros(3, dtype=float)
        self._initialized = True

    def step(
        self,
        *,
        depth_reference_m,
        heading_reference_rad,
        propeller_rpm,
        duration_s,
        current_ned_m_s=(0.0, 0.0),
    ):
        """Advance PVS dynamics for one bounded high-level duration."""
        if not self._initialized:
            raise RuntimeError('reset must be called before step')
        depth = float(depth_reference_m)
        heading = float(heading_reference_rad)
        rpm = float(propeller_rpm)
        duration = float(duration_s)
        values = (depth, heading, rpm, duration)
        if not all(math.isfinite(value) for value in values):
            raise ValueError('reference and duration values must be finite')
        if rpm < 0.0 or duration <= 0.0:
            raise ValueError('rpm and duration must be non-negative')
        ratio = duration / self.step_s
        substeps = int(round(ratio))
        if substeps <= 0 or not math.isclose(
            ratio,
            substeps,
            rel_tol=0.0,
            abs_tol=1.0e-9,
        ):
            raise ValueError('duration_s must be divisible by step_s')
        current = _finite_vector(
            current_ned_m_s,
            2,
            'current_ned_m_s',
        )
        self._vehicle.ref_z = depth
        self._vehicle.ref_psi = math.degrees(heading)
        self._vehicle.ref_n = rpm
        self._vehicle.V_c = float(np.linalg.norm(current))
        self._vehicle.beta_c = math.atan2(current[1], current[0])
        for _ in range(substeps):
            command = self._vehicle.depthHeadingAutopilot(
                self._attitude,
                self._velocity,
                self.step_s,
                control=self.control_mode,
                k_yaw=list(self.yaw_gains),
                k_depth=list(self.depth_gains),
            )
            self._velocity, self._actuators = self._vehicle.dynamics(
                self._attitude,
                self._velocity,
                self._actuators,
                command,
                self.step_s,
            )
            self._attitude = self._attitude_euler(
                self._attitude,
                self._velocity,
                self.step_s,
            )
        self.last_command = np.asarray(command, dtype=float).copy()
        return self.position_m, self.heading_rad

    @property
    def position_m(self):
        """Return the current NED position with positive-down depth."""
        return self._attitude[:3].copy()

    @property
    def heading_rad(self):
        """Return the wrapped NED heading angle."""
        return float(wrap_to_pi(self._attitude[5]))

    @property
    def velocity_frd(self):
        """Return the current six-component FRD velocity vector."""
        return self._velocity.copy()

    @property
    def actuator_state(self):
        """Return actual rudder, stern-plane and propeller states."""
        return self._actuators.copy()


def _validate_gains(gains, name):
    values = tuple(float(value) for value in gains)
    if len(values) != 3 or not all(math.isfinite(value) for value in values):
        raise ValueError(f'{name} must contain three finite values')
    return values


def _finite_vector(values, size, name):
    vector = np.asarray(values, dtype=float).reshape(-1)
    if vector.shape != (size,):
        raise ValueError(f'{name} must have shape ({size},)')
    if not np.all(np.isfinite(vector)):
        raise ValueError(f'{name} must contain finite values')
    return vector
