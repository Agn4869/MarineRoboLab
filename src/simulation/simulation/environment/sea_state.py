"""Seeded long-crested deep-water seas and a separate steady NED current."""
from dataclasses import dataclass, fields
import math

import numpy as np

from .current import ConstantCurrentNED
from .disturbance import AccelerationDisturbance3DOF
from .jonswap_wave_current import jonswap_spectrum


@dataclass(frozen=True)
class SeaState:
    """Headings point toward propagation, clockwise from north (degrees).

    The three gains map surface slope to illustrative body accelerations.
    They are not measured vessel response operators. Zero height disables waves.
    """
    current_m_s: float = 0.
    current_deg: float = 90.
    hs_m: float = 0.
    tp_s: float = 5.
    wave_deg: float = 90.
    gamma: float = 3.3
    surge_gain: float = .22
    sway_gain: float = .30
    yaw_gain: float = .045

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            if not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"Expected finite {field.name}")
        if self.current_m_s < 0 or self.hs_m < 0 or self.tp_s <= 0 or self.gamma < 1:
            raise ValueError("Require current and Hs >= 0, Tp > 0, gamma >= 1")

    def realize(self, seed):
        return WaveTrain(self, seed)


class WaveTrain:
    """A pure space/time field. Controllers share phases, not sampled paths."""
    def __init__(self, sea, seed):
        self.sea = sea
        rng = np.random.default_rng(seed)
        self.current = ConstantCurrentNED(sea.current_m_s, math.radians(sea.current_deg))
        self.direction = math.radians(sea.wave_deg)
        self.axis = np.array([math.cos(self.direction), math.sin(self.direction)])
        # Uniform frequency bins. The constant bin width cancels in normalization.
        f = np.linspace(.35, 3.5, 96) / sea.tp_s
        density = jonswap_spectrum(f, 1., 9.81, 1 / sea.tp_s, sea.gamma)
        self.amplitude = sea.hs_m / 4 * np.sqrt(2 * density / density.sum())
        self.omega = 2 * np.pi * f
        self.k = self.omega**2 / 9.81
        self.phase = rng.uniform(0, 2*np.pi, len(f))

    def sample(self, time_s, pose_ned):
        """Return elevation (m) and additive FRD acceleration at [N,E,yaw]."""
        pose = np.asarray(pose_ned, dtype=float)
        if pose.shape != (3,) or not np.isfinite(pose).all() or not math.isfinite(time_s):
            raise ValueError("Expected finite time and [north, east, yaw]")
        if self.sea.hs_m == 0:
            return 0., AccelerationDisturbance3DOF()
        angle = self.k * (pose[:2] @ self.axis) - self.omega * time_s + self.phase
        height = float(self.amplitude @ np.cos(angle))
        downhill = float((self.k * self.amplitude) @ np.sin(angle))
        relative = self.direction - pose[2]
        lateral = downhill * math.sin(relative)
        return height, AccelerationDisturbance3DOF(
            self.sea.surge_gain * downhill * math.cos(relative),
            self.sea.sway_gain * lateral, self.sea.yaw_gain * lateral)
