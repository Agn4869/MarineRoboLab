# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Run repeatable depth-control comparisons for the ArmsAUV model."""

from dataclasses import dataclass
import math

import numpy as np

from simulation.control.adrc_armsauv import (
    DepthADRCControllerArmsAUV,
    DepthADRCSigmoidControllerArmsAUV,
    DepthADRCSMCControllerArmsAUV,
)
from simulation.control.command_levels import DepthReference
from simulation.control.depth_pid_armsauv import DepthPIDControllerArmsAUV
from simulation.dynamics.armsauv_longitudinal import (
    ArmsAUVLongitudinalModel,
    ArmsAUVLongitudinalState,
)
from simulation.sensors.armsauv import ArmsAUVSensorModel


@dataclass(frozen=True)
class DepthControlTrajectoryArmsAUV:
    """Store ArmsAUV truth, observation, command, and observer histories."""

    name: str
    time_s: np.ndarray
    target_depth_m: np.ndarray
    depth_m: np.ndarray
    observed_depth_m: np.ndarray
    pitch_rad: np.ndarray
    pitch_rate_rad_s: np.ndarray
    stern_angle_rad: np.ndarray
    desired_pitch_rad: np.ndarray
    estimated_disturbance_deg_s2: np.ndarray

    @property
    def metrics(self):
        """Compute diagnostics from this run, without writing any files."""
        return depth_control_metrics_armsauv(self)

    @property
    def rmse(self):
        """Depth tracking error in metres."""
        return self.metrics['rmse_m']

    def plot(self, path=None):
        """Show depth and stern angle or save one image to path."""
        from simulation.visualization.depth_comparison import plot_depth
        plot_depth({self.name: self}, path)


CONTROLLERS = {
    'PID': DepthPIDControllerArmsAUV,
    'ADRC': DepthADRCControllerArmsAUV,
    'ADRC-S': DepthADRCSigmoidControllerArmsAUV,
    'ADRC-SMC': DepthADRCSMCControllerArmsAUV,
}


def make_controller(name, pid=None, adrc=None):
    """Create only the requested feedback controller."""
    if name not in CONTROLLERS:
        raise ValueError(f"Choose from {', '.join(CONTROLLERS)}")
    cls = CONTROLLERS[name]
    return cls(**(pid or {})) if name == 'PID' else cls(adrc)


def controllers(pid=None, adrc=None):
    """Return fresh controllers with their concise display names."""
    return {name: make_controller(name, pid, adrc) for name in CONTROLLERS}


def sensor_model(seed):
    """Return the common reproducible simulated sensor configuration."""
    return ArmsAUVSensorModel(
        depth_std_m=0.01,
        pitch_std_rad=math.radians(0.2),
        pitch_rate_std_rad_s=math.radians(0.1),
        seed=seed,
    )


def simulate_depth_controller_armsauv(
    name,
    controller,
    target_depth_m=3.0,
    duration_s=50.0,
    dt=0.05,
    sensor_model=None,
):
    """Run one controller through the same sensor-to-dynamics data path."""
    duration_s = float(duration_s)
    dt = float(dt)
    if not math.isfinite(duration_s) or duration_s <= 0.0:
        raise ValueError('duration_s must be finite and positive')
    if not math.isfinite(dt) or dt <= 0.0:
        raise ValueError('dt must be finite and positive')

    model = ArmsAUVLongitudinalModel()
    sensors = sensor_model or ArmsAUVSensorModel()
    reference = DepthReference(desired_depth_m=target_depth_m)
    state = ArmsAUVLongitudinalState()
    steps = int(round(duration_s / dt))
    if steps < 1:
        raise ValueError('duration_s must yield at least one step')

    time_s = np.arange(1, steps + 1, dtype=float) * dt
    target = np.full(steps, target_depth_m, dtype=float)
    depth = np.empty(steps, dtype=float)
    observed_depth = np.empty(steps, dtype=float)
    pitch = np.empty(steps, dtype=float)
    pitch_rate = np.empty(steps, dtype=float)
    stern = np.empty(steps, dtype=float)
    desired_pitch = np.full(steps, np.nan, dtype=float)
    disturbance = np.full(steps, np.nan, dtype=float)

    for index in range(steps):
        # Every controller receives a sensor sample. Ground truth is used only
        # by the vehicle model and by offline evaluation below.
        observation = sensors.sample(state)
        command = controller.update(reference, observation, dt)
        state = model.step(state, command, dt)

        depth[index] = state.depth_m
        observed_depth[index] = observation.depth_m
        pitch[index] = state.pitch_rad
        pitch_rate[index] = state.pitch_rate_rad_s
        stern[index] = command.stern_angle_rad

        diagnostics = getattr(controller, 'diagnostics', None)
        if diagnostics is not None:
            desired_pitch[index] = diagnostics.desired_pitch_rad
            disturbance[index] = (
                diagnostics.estimated_disturbance_deg_s2
            )

    return DepthControlTrajectoryArmsAUV(
        name=str(name),
        time_s=time_s,
        target_depth_m=target,
        depth_m=depth,
        observed_depth_m=observed_depth,
        pitch_rad=pitch,
        pitch_rate_rad_s=pitch_rate,
        stern_angle_rad=stern,
        desired_pitch_rad=desired_pitch,
        estimated_disturbance_deg_s2=disturbance,
    )


def depth_control_metrics_armsauv(trajectory, tolerance_m=0.1):
    """Return ArmsAUV accuracy, attitude, and actuator-effort metrics."""
    if not isinstance(trajectory, DepthControlTrajectoryArmsAUV):
        raise TypeError(
            'trajectory must be a DepthControlTrajectoryArmsAUV'
        )
    error = trajectory.target_depth_m - trajectory.depth_m
    positive_overshoot = np.maximum(
        trajectory.depth_m - trajectory.target_depth_m,
        0.0,
    )

    settling_time_s = math.nan
    within = np.abs(error) <= float(tolerance_m)
    for index in range(within.size):
        if np.all(within[index:]):
            settling_time_s = float(trajectory.time_s[index])
            break

    stern_delta = np.diff(trajectory.stern_angle_rad, prepend=0.0)
    return {
        'final_error_m': float(error[-1]),
        'rmse_m': float(np.sqrt(np.mean(error * error))),
        'overshoot_m': float(np.max(positive_overshoot)),
        'settling_time_s': settling_time_s,
        'max_abs_pitch_deg': float(
            np.degrees(np.max(np.abs(trajectory.pitch_rad)))
        ),
        'max_abs_stern_deg': float(
            np.degrees(np.max(np.abs(trajectory.stern_angle_rad)))
        ),
        'stern_total_variation_deg': float(
            np.degrees(np.sum(np.abs(stern_delta)))
        ),
    }
