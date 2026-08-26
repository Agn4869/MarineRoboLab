# Copyright 2026 WangHR
# Licensed under the MIT License.

"""
Legacy-informed ADRC for the ArmsAUV longitudinal model.

The public interface uses SI units. The nonlinear ADRC core keeps the
historical degree-based tuning values so the first migration can be compared
with the Raspberry Pi controller before retuning the algorithm in radians.
"""

from dataclasses import dataclass
import math

from simulation.control.command_levels import DepthReference
from simulation.dynamics.armsauv_longitudinal import ArmsAUVCommand
from simulation.sensors.armsauv import ArmsAUVSensorSample


def _legacy_sign(value):
    return 1.0 if value > 0.0 else -1.0


def _clamp(value, limit):
    return max(-limit, min(limit, float(value)))


def _fal(error, alpha, delta):
    """Return the nonlinear error function used by the legacy ESO."""
    if abs(error) <= delta:
        return error / (delta ** (1.0 - alpha))
    return (abs(error) ** alpha) * _legacy_sign(error)


def _fhan(x1, x2, acceleration, step):
    """Return Han's fastest-control synthesis function."""
    d = acceleration * step
    d0 = step * d
    y = x1 + step * x2
    a0 = math.sqrt(d * d + 8.0 * acceleration * abs(y))
    if abs(y) > d0:
        a = x2 + (a0 - d) * 0.5 * _legacy_sign(y)
    else:
        a = x2 + y / step
    if abs(a) > d:
        return -acceleration * _legacy_sign(a)
    return -acceleration * a / d


@dataclass(frozen=True)
class ADRCConfigArmsAUV:
    """Configure the migrated depth and pitch ADRC loops."""

    control_period_s: float = 0.2
    propeller_force_n: float = 2.4
    stern_limit_rad: float = math.radians(20.0)
    depth_lookahead_m: float = 3.0
    desired_pitch_limit_deg: float = 25.0
    depth_td_acceleration: float = 0.4
    depth_rate_limit_m_s: float = 0.1
    pitch_td_acceleration_deg_s2: float = 20.0
    pitch_rate_limit_deg_s: float = 100.0
    observer_b0: float = -1.589
    observer_beta01: float = 20.0
    observer_beta02: float = 80.0
    observer_beta03: float = 80.0
    observer_delta_deg: float = 0.05
    observer_nominal_period_s: float = 0.05
    disturbance_filter_alpha: float = 0.1
    nlsef_c: float = 0.1
    nlsef_acceleration_deg_s2: float = 33.0
    nlsef_step_s: float = 0.35
    sigmoid_kp: float = 0.07
    sigmoid_kd: float = 0.06
    smc_c: float = 5.0
    smc_k: float = 2.0
    smc_eta_deg_s2: float = 1.0
    smc_boundary_deg_s: float = 0.5

    def __post_init__(self):
        """Reject invalid timing, limits, and ADRC coefficients."""
        values = tuple(float(value) for value in self.__dict__.values())
        if not all(math.isfinite(value) for value in values):
            raise ValueError('ADRC configuration values must be finite')
        positive = (
            self.control_period_s,
            self.stern_limit_rad,
            self.depth_lookahead_m,
            self.desired_pitch_limit_deg,
            self.depth_td_acceleration,
            self.depth_rate_limit_m_s,
            self.pitch_td_acceleration_deg_s2,
            self.pitch_rate_limit_deg_s,
            self.observer_beta01,
            self.observer_beta02,
            self.observer_beta03,
            self.observer_delta_deg,
            self.observer_nominal_period_s,
            self.disturbance_filter_alpha,
            self.nlsef_c,
            self.nlsef_acceleration_deg_s2,
            self.nlsef_step_s,
            self.sigmoid_kp,
            self.sigmoid_kd,
            self.smc_c,
            self.smc_k,
            self.smc_eta_deg_s2,
            self.smc_boundary_deg_s,
        )
        if any(value <= 0.0 for value in positive):
            raise ValueError('ADRC timing, limits, and gains must be positive')
        if self.disturbance_filter_alpha > 1.0:
            raise ValueError('disturbance_filter_alpha must not exceed one')
        if abs(self.observer_b0) < 1e-12:
            raise ValueError('observer_b0 must be non-zero')


@dataclass(frozen=True)
class ADRCDiagnosticsArmsAUV:
    """Expose important ADRC signals for plotting and regression tests."""

    desired_depth_m: float = 0.0
    desired_depth_rate_m_s: float = 0.0
    desired_pitch_rad: float = 0.0
    desired_pitch_rate_rad_s: float = 0.0
    estimated_pitch_rad: float = 0.0
    estimated_pitch_rate_rad_s: float = 0.0
    estimated_disturbance_deg_s2: float = 0.0
    stern_angle_rad: float = 0.0
    control_updated: bool = False


class _TrackingDifferentiator:
    """Keep one value and derivative for the legacy TD equation."""

    def __init__(self):
        self.reset()

    def reset(self, value=0.0, derivative=0.0):
        self.value = float(value)
        self.derivative = float(derivative)
        self._unlimited_derivative = float(derivative)

    def step(self, target, acceleration, derivative_limit, dt):
        error = self.value - float(target)
        self._unlimited_derivative += dt * _fhan(
            error,
            self._unlimited_derivative,
            acceleration,
            dt * 3.0,
        )
        self.derivative = _clamp(
            self._unlimited_derivative,
            derivative_limit,
        )
        self.value += self.derivative * dt


class _PitchExtendedStateObserver:
    """Estimate pitch, pitch rate, and lumped pitch disturbance."""

    def __init__(self, config):
        self._config = config
        self.reset()

    def reset(self, pitch_deg=0.0, pitch_rate_deg_s=0.0):
        self.pitch_deg = float(pitch_deg)
        self.pitch_rate_deg_s = float(pitch_rate_deg_s)
        self.disturbance_deg_s2 = 0.0

    def step(self, measured_pitch_deg, stern_angle_deg, dt):
        config = self._config
        error = self.pitch_deg - float(measured_pitch_deg)
        self.disturbance_deg_s2 += (
            -config.observer_beta03
            * _fal(error, 0.25, config.observer_delta_deg)
            * dt
        )
        self.pitch_rate_deg_s += (
            self.disturbance_deg_s2
            + float(stern_angle_deg) * config.observer_b0
            - config.observer_beta02
            * _fal(error, 0.5, config.observer_delta_deg)
        ) * dt
        self.pitch_deg += (
            self.pitch_rate_deg_s - error * config.observer_beta01
        ) * dt


class DepthADRCControllerArmsAUV:
    """Map noisy longitudinal observations to a held stern-plane command."""

    def __init__(self, config=None):
        """Configure the controller and initialize its internal states."""
        self.config = config or ADRCConfigArmsAUV()
        self._depth_td = _TrackingDifferentiator()
        self._pitch_td = _TrackingDifferentiator()
        self._observer = _PitchExtendedStateObserver(self.config)
        self.reset()

    @property
    def diagnostics(self):
        """Return signals from the most recent observer/control update."""
        return self._diagnostics

    def reset(self, observation=None):
        """Clear history and optionally align states with an observation."""
        if observation is not None:
            self._validate_observation(observation)
            depth_m = observation.depth_m
            pitch_deg = math.degrees(observation.pitch_rad)
            pitch_rate_deg_s = math.degrees(
                observation.pitch_rate_rad_s
            )
        else:
            depth_m = 0.0
            pitch_deg = 0.0
            pitch_rate_deg_s = 0.0

        self._depth_td.reset(depth_m)
        self._pitch_td.reset(pitch_deg)
        self._observer.reset(pitch_deg, pitch_rate_deg_s)
        self._filtered_disturbance_deg_s2 = 0.0
        self._control_elapsed_s = 0.0
        self._stern_angle_deg = 0.0
        self._initialized = observation is not None
        self._diagnostics = ADRCDiagnosticsArmsAUV(
            desired_depth_m=depth_m,
            desired_pitch_rad=math.radians(pitch_deg),
            estimated_pitch_rad=math.radians(pitch_deg),
            estimated_pitch_rate_rad_s=math.radians(pitch_rate_deg_s),
        )

    @staticmethod
    def _validate_observation(observation):
        if not isinstance(observation, ArmsAUVSensorSample):
            raise TypeError('observation must be an ArmsAUVSensorSample')

    def update(self, reference, observation, dt):
        """Advance the 20 Hz observer and the held 5 Hz control output."""
        if not isinstance(reference, DepthReference):
            raise TypeError('reference must be a DepthReference')
        self._validate_observation(observation)
        dt = float(dt)
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError('dt must be finite and positive')

        if not self._initialized:
            self.reset(observation)

        # Only this narrow boundary converts SI radians to the degree-based
        # tuning used by the historical Raspberry Pi controller.
        pitch_deg = math.degrees(observation.pitch_rad)

        # The ESO runs at every sensor update and sees the actuator command
        # that was actually held over the preceding integration step.
        self._observer.step(pitch_deg, self._stern_angle_deg, dt)
        filter_alpha = 1.0 - (
            (1.0 - self.config.disturbance_filter_alpha)
            ** (dt / self.config.observer_nominal_period_s)
        )
        self._filtered_disturbance_deg_s2 += filter_alpha * (
            self._observer.disturbance_deg_s2
            - self._filtered_disturbance_deg_s2
        )

        # The old system ran the observer at 20 Hz and the controller at 5 Hz.
        # Accumulating time here preserves that multirate behavior without
        # tying the pure controller to a ROS timer.
        self._control_elapsed_s += dt
        control_updated = False
        period = self.config.control_period_s
        while self._control_elapsed_s + 1e-12 >= period:
            self._control_elapsed_s -= period
            self._update_control(reference, observation, period)
            control_updated = True

        stern_angle_rad = math.radians(self._stern_angle_deg)
        self._diagnostics = ADRCDiagnosticsArmsAUV(
            desired_depth_m=self._depth_td.value,
            desired_depth_rate_m_s=self._depth_td.derivative,
            desired_pitch_rad=math.radians(self._pitch_td.value),
            desired_pitch_rate_rad_s=math.radians(
                self._pitch_td.derivative
            ),
            estimated_pitch_rad=math.radians(self._observer.pitch_deg),
            estimated_pitch_rate_rad_s=math.radians(
                self._observer.pitch_rate_deg_s
            ),
            estimated_disturbance_deg_s2=(
                self._filtered_disturbance_deg_s2
            ),
            stern_angle_rad=stern_angle_rad,
            control_updated=control_updated,
        )
        return ArmsAUVCommand(
            propeller_force_n=self.config.propeller_force_n,
            stern_angle_rad=stern_angle_rad,
        )

    def _update_control(self, reference, observation, dt):
        config = self.config

        # Outer loop: smooth the requested depth, then convert depth error to
        # a bounded nose-down/nose-up pitch reference through depth LOS.
        self._depth_td.step(
            reference.desired_depth_m,
            config.depth_td_acceleration,
            config.depth_rate_limit_m_s,
            dt,
        )
        depth_error_m = self._depth_td.value - observation.depth_m
        desired_pitch_deg = -math.degrees(
            math.atan(depth_error_m / config.depth_lookahead_m)
        )
        desired_pitch_deg = _clamp(
            desired_pitch_deg,
            config.desired_pitch_limit_deg,
        )

        # Inner loop: smooth the pitch reference before calculating pitch and
        # pitch-rate errors. This is shared by every ADRC control-law variant.
        self._pitch_td.step(
            desired_pitch_deg,
            config.pitch_td_acceleration_deg_s2,
            config.pitch_rate_limit_deg_s,
            dt,
        )

        pitch_error_deg = self._pitch_td.value - self._observer.pitch_deg
        pitch_rate_error_deg_s = (
            self._pitch_td.derivative
            - math.degrees(observation.pitch_rate_rad_s)
        )

        stern_angle_deg = self._control_law_deg(
            pitch_error_deg,
            pitch_rate_error_deg_s,
        )
        self._stern_angle_deg = _clamp(
            stern_angle_deg,
            math.degrees(config.stern_limit_rad),
        )

    def _control_law_deg(self, pitch_error_deg, pitch_rate_error_deg_s):
        """Return the standard NLSEF plus ESO disturbance compensation."""
        config = self.config
        feedback_deg = _fhan(
            pitch_error_deg,
            config.nlsef_c * pitch_rate_error_deg_s,
            config.nlsef_acceleration_deg_s2,
            config.nlsef_step_s,
        )
        return feedback_deg - (
            self._filtered_disturbance_deg_s2 / config.observer_b0
        )


class DepthADRCSigmoidControllerArmsAUV(DepthADRCControllerArmsAUV):
    """Use the historical smooth sigmoid pitch feedback with the ESO."""

    def _control_law_deg(self, pitch_error_deg, pitch_rate_error_deg_s):
        """Return bounded smooth feedback plus disturbance compensation."""
        config = self.config

        # The legacy ADRC-S implementation defined its errors as measured
        # minus desired, opposite to the common desired-minus-measured errors
        # used by this module.
        activation = (
            -config.sigmoid_kp * pitch_error_deg
            - config.sigmoid_kd * pitch_rate_error_deg_s
        )
        activation = _clamp(activation, 60.0)
        feedback_deg = math.degrees(config.stern_limit_rad) * (
            2.0 / (1.0 + math.exp(-activation)) - 1.0
        )
        return feedback_deg - (
            self._filtered_disturbance_deg_s2 / config.observer_b0
        )


class DepthADRCSMCControllerArmsAUV(DepthADRCControllerArmsAUV):
    """Combine the shared ESO with a boundary-layer sliding-mode law."""

    def _control_law_deg(self, pitch_error_deg, pitch_rate_error_deg_s):
        """Return the ADRC-SMC stern command in historical degree units."""
        config = self.config
        sliding_surface = (
            config.smc_c * pitch_error_deg + pitch_rate_error_deg_s
        )

        # A thin saturation boundary replaces an ideal sign function. It
        # preserves the legacy SMC structure while avoiding numerical chatter
        # when noisy sensor samples repeatedly cross s = 0.
        switching = _clamp(
            sliding_surface / config.smc_boundary_deg_s,
            1.0,
        )
        numerator = (
            config.smc_c * pitch_rate_error_deg_s
            + config.smc_k * sliding_surface
            + config.smc_eta_deg_s2 * switching
            - self._filtered_disturbance_deg_s2
        )
        return numerator / config.observer_b0


# Deliberate extension boundary:
# - LQR needs an ArmsAUV-specific linearization and computed gain matrix.
# - STSMC needs surge/heave observations and validated hydrodynamic terms.
# - MFAC needs protected online parameter updates and actuator-history tests.
# They remain documented equations rather than inactive placeholder classes.
