# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Legacy-compatible ArmsAUV fin and propeller PWM calibration."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ArmsAUVPwmCalibration:
    """Store the Raspberry Pi/PCA9685 calibration constants."""

    rudder_mid_pwm: tuple = (1460.0, 880.0, 1400.0, 1220.0)
    propeller_mid_pwm: float = 1385.0
    pwm_per_degree: float = 11.11
    max_angle_rad: float = math.radians(33.0)
    upper_rudder_scale: float = 0.5

    def __post_init__(self):
        """Validate calibration values before they reach hardware."""
        if len(self.rudder_mid_pwm) != 4:
            raise ValueError('rudder_mid_pwm must contain four values')
        values = (
            *self.rudder_mid_pwm,
            self.propeller_mid_pwm,
            self.pwm_per_degree,
            self.max_angle_rad,
            self.upper_rudder_scale,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('PWM calibration values must be finite')
        if self.pwm_per_degree <= 0.0:
            raise ValueError('pwm_per_degree must be positive')
        if self.max_angle_rad <= 0.0:
            raise ValueError('max_angle_rad must be positive')
        if self.upper_rudder_scale <= 0.0:
            raise ValueError('upper_rudder_scale must be positive')


@dataclass(frozen=True)
class ArmsAUVPwmOutput:
    """Store the four fin PWM values and one propeller PWM value."""

    fin_pwm: tuple
    propeller_pwm: int


class ArmsAUVPwmMapper:
    """Convert physical actuator commands to legacy PCA9685 values."""

    def __init__(self, calibration=None):
        """Use the historical calibration unless one is provided."""
        self.calibration = calibration or ArmsAUVPwmCalibration()

    @staticmethod
    def _finite(value, name):
        value = float(value)
        if not math.isfinite(value):
            raise ValueError(f'{name} must be finite')
        return value

    def _limit(self, angle_rad):
        limit = self.calibration.max_angle_rad
        return max(-limit, min(limit, angle_rad))

    def map(
        self,
        rudder_angle_rad,
        stern_angle_rad,
        propeller_offset_pwm=0.0,
        heel_angle_rad=0.0,
        x_rudder=False,
    ):
        """Return bounded PWM values for cruciform or X-rudder mixing."""
        rudder = self._limit(
            self._finite(rudder_angle_rad, 'rudder_angle_rad')
        )
        stern = self._limit(
            self._finite(stern_angle_rad, 'stern_angle_rad')
        )
        heel = self._finite(heel_angle_rad, 'heel_angle_rad')
        propeller_offset = self._finite(
            propeller_offset_pwm, 'propeller_offset_pwm'
        )

        if x_rudder:
            rudder_02 = self._limit((rudder - stern) / math.sqrt(2.0))
            rudder_13 = self._limit((rudder + stern) / math.sqrt(2.0))
        else:
            rudder_02 = rudder
            rudder_13 = stern

        stern_left = self._limit(rudder_13 - heel)
        stern_right = self._limit(rudder_13 + heel)
        to_degrees = 180.0 / math.pi
        gain = self.calibration.pwm_per_degree
        mid = self.calibration.rudder_mid_pwm

        fin_pwm = (
            int(
                self.calibration.upper_rudder_scale
                * (mid[0] + rudder_02 * to_degrees * gain)
            ),
            int(mid[1] + stern_right * to_degrees * gain),
            int(mid[2] - rudder_02 * to_degrees * gain),
            int(mid[3] - stern_left * to_degrees * gain),
        )
        propeller_pwm = int(
            self.calibration.propeller_mid_pwm + propeller_offset
        )
        return ArmsAUVPwmOutput(
            fin_pwm=fin_pwm,
            propeller_pwm=propeller_pwm,
        )
