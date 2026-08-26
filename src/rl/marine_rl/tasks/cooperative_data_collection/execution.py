# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Optional PVS execution and USBL observation boundaries."""

from dataclasses import dataclass
import math

import numpy as np
from simulation.dynamics.remus100_pvs import Remus100PVSModel
from simulation.environment.jonswap_wave_current import (
    JonswapCurrentField,
)
from simulation.sensors.usv_usbl import USBL


@dataclass(frozen=True)
class DataCollectionExecutionConfig:
    """Configure the optional REMUS100 execution and sensing path."""

    mode: str = 'ideal'
    pvs_step_s: float = 0.05
    control_mode: str = 'Ssurface_nref_nv'
    yaw_gains: tuple = (2.0, 1.0, 0.01)
    depth_gains: tuple = (1.0, 1.0, 0.01)
    minimum_rpm: float = 760.0
    maximum_rpm: float = 1520.0
    wave_amplitude: float = 0.0
    wave_resolution_m: float = 5.0
    use_usbl: bool = False

    def __post_init__(self):
        """Validate modes, gains and physical integration settings."""
        if self.mode not in ('ideal', 'pvs_remus100'):
            raise ValueError('mode must be ideal or pvs_remus100')
        if not isinstance(self.control_mode, str) or not self.control_mode:
            raise ValueError('control_mode must be a non-empty string')
        for name in ('yaw_gains', 'depth_gains'):
            gains = getattr(self, name)
            if len(gains) != 3:
                raise ValueError(f'{name} must contain three values')
            if not all(math.isfinite(float(value)) for value in gains):
                raise ValueError(f'{name} must contain finite values')
        values = (
            self.pvs_step_s,
            self.minimum_rpm,
            self.maximum_rpm,
            self.wave_resolution_m,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('execution settings must be finite')
        if any(float(value) <= 0.0 for value in values):
            raise ValueError('execution settings must be positive')
        if self.minimum_rpm > self.maximum_rpm:
            raise ValueError('minimum_rpm exceeds maximum_rpm')
        if (
            not math.isfinite(float(self.wave_amplitude))
            or self.wave_amplitude < 0.0
        ):
            raise ValueError('wave_amplitude must be non-negative')
        if not isinstance(self.use_usbl, bool):
            raise TypeError('use_usbl must be boolean')

    @classmethod
    def from_mapping(cls, values):
        """Create execution settings from a JSON-compatible mapping."""
        if not isinstance(values, dict):
            raise TypeError('execution config values must be a mapping')
        payload = dict(values)
        for name in ('yaw_gains', 'depth_gains'):
            if name in payload:
                payload[name] = tuple(payload[name])
        return cls(**payload)


class PVSRemus100Executor:
    """Execute high-level references through PVS REMUS100 dynamics."""

    def __init__(self, config):
        """Store execution settings for a team of REMUS100 models."""
        if not isinstance(config, DataCollectionExecutionConfig):
            raise TypeError(
                'config must be a DataCollectionExecutionConfig'
            )
        if config.mode != 'pvs_remus100':
            raise ValueError('PVS executor requires pvs_remus100 mode')
        self.config = config
        self._initialized = False

    def reset(self, positions_m, headings_rad, scenario, *, seed=None):
        """Create one REMUS100 state per AUV for a new episode."""
        positions, headings = _validate_pose_rows(
            positions_m,
            headings_rad,
            scenario.vehicle_count,
        )
        initial_rpm = self.config.minimum_rpm
        self._models = []
        for index in range(scenario.vehicle_count):
            model = Remus100PVSModel(
                step_s=self.config.pvs_step_s,
                control_mode=self.config.control_mode,
                yaw_gains=self.config.yaw_gains,
                depth_gains=self.config.depth_gains,
            )
            model.reset(
                positions[index],
                headings[index],
                propeller_rpm=initial_rpm,
            )
            self._models.append(model)
        self._positions_m = positions.copy()
        self._depth_reference_m = positions[:, 2].copy()
        self._heading_reference_rad = headings.copy()
        self._time_s = 0.0
        self._current_field = None
        if self.config.wave_amplitude > 0.0:
            wave_seed = scenario.seed if seed is None else seed
            self._current_field = JonswapCurrentField(
                scenario.area_x_m,
                scenario.area_y_m,
                water_depth_m=scenario.maximum_depth_m,
                amplitude=self.config.wave_amplitude,
                resolution_m=self.config.wave_resolution_m,
                seed=wave_seed,
            )
        self._initialized = True

    def __call__(self, positions_m, headings_rad, references, scenario):
        """Advance all REMUS100 vehicles by one high-level decision."""
        if not self._initialized:
            self.reset(
                positions_m,
                headings_rad,
                scenario,
                seed=scenario.seed,
            )
        self._depth_reference_m += (
            references.depth_rate_m_s * scenario.dt
        )
        self._heading_reference_rad = _wrap_to_pi(
            self._heading_reference_rad
            + references.yaw_rate_rad_s * scenario.dt
        )
        rpm = _speed_to_rpm(references.speed_m_s, scenario, self.config)
        currents = np.zeros((scenario.vehicle_count, 2), dtype=float)
        if self._current_field is not None:
            currents = self._current_field.sample(
                self._positions_m,
                self._time_s,
            )

        positions = []
        headings = []
        commands = []
        for index, model in enumerate(self._models):
            position, heading = model.step(
                depth_reference_m=self._depth_reference_m[index],
                heading_reference_rad=self._heading_reference_rad[index],
                propeller_rpm=rpm[index],
                duration_s=scenario.dt,
                current_ned_m_s=currents[index],
            )
            positions.append(position)
            headings.append(heading)
            commands.append(model.last_command)
        self._positions_m = np.asarray(positions, dtype=float)
        self.last_commands = np.asarray(commands, dtype=float)
        self._time_s += scenario.dt
        return (
            self._positions_m.copy(),
            np.asarray(headings, dtype=float),
        )


class USBLPositionObserver:
    """Expose noisy AUV positions measured from one surface relay."""

    def __init__(self, scenario, *, seed=0):
        """Place one relay at the horizontal center of the task area."""
        self._relay_position_m = np.array([
            0.5 * scenario.area_x_m,
            0.5 * scenario.area_y_m,
            0.0,
        ])
        self._sensor = USBL(seed=seed)

    def reset(self, *, seed=None):
        """Reset acoustic noise for a new deterministic episode."""
        self._sensor.reset(seed)

    def __call__(self, positions_m):
        """Return one noisy position estimate for each true position."""
        positions = np.asarray(positions_m, dtype=float)
        if positions.ndim != 2 or positions.shape[1] != 3:
            raise ValueError('positions_m must have shape (N, 3)')
        rows = []
        for index, position in enumerate(positions):
            relay_to_vehicle = self._relay_position_m - position
            estimate = self._sensor.calcPosit(
                relay_to_vehicle,
                idx=index % len(self._sensor.f),
            )
            rows.append(self._relay_position_m - estimate)
        return np.asarray(rows, dtype=float)


def build_execution_components(scenario, config, *, seed=0):
    """Build optional executor and observer objects from one config."""
    if not isinstance(config, DataCollectionExecutionConfig):
        raise TypeError('config must be a DataCollectionExecutionConfig')
    if config.mode == 'ideal':
        if config.wave_amplitude > 0.0:
            raise ValueError('wave current requires pvs_remus100 mode')
        executor = None
    else:
        executor = PVSRemus100Executor(config)
    observer = None
    if config.use_usbl:
        observer = USBLPositionObserver(scenario, seed=seed)
    return executor, observer


def _speed_to_rpm(speed_m_s, scenario, config):
    span = scenario.maximum_speed_m_s - scenario.minimum_speed_m_s
    if span <= 0.0:
        ratio = np.zeros_like(speed_m_s, dtype=float)
    else:
        ratio = (
            np.asarray(speed_m_s, dtype=float)
            - scenario.minimum_speed_m_s
        ) / span
    return config.minimum_rpm + np.clip(ratio, 0.0, 1.0) * (
        config.maximum_rpm - config.minimum_rpm
    )


def _validate_pose_rows(positions_m, headings_rad, vehicle_count):
    positions = np.asarray(positions_m, dtype=float)
    headings = np.asarray(headings_rad, dtype=float)
    if positions.shape != (vehicle_count, 3):
        raise ValueError('positions_m must have shape (N, 3)')
    if headings.shape != (vehicle_count,):
        raise ValueError('headings_rad must have shape (N,)')
    if not np.all(np.isfinite(positions)):
        raise ValueError('positions_m must contain finite values')
    if not np.all(np.isfinite(headings)):
        raise ValueError('headings_rad must contain finite values')
    return positions.copy(), headings.copy()


def _wrap_to_pi(angle_rad):
    return (np.asarray(angle_rad) + np.pi) % (2.0 * np.pi) - np.pi
