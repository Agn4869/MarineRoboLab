"""Research baselines for first-order yaw-rate tracking (SI units)."""
from dataclasses import dataclass

import numpy as np

from .methods import RateADRC

B = .026258  # nominal small-angle input gain


@dataclass
class Sliding:
    """Integral sliding surface with a finite boundary layer."""
    slope: float = .22
    switch: float = .004
    width: float = .003

    def reset(self):
        self.integral = 0.

    def update(self, s, dt):
        e = s["target_rate"] - s["rate"]
        self.integral = np.clip(self.integral + dt*e, -.025, .025)
        surface = e + self.slope*self.integral
        return (self.slope*e + self.switch*np.tanh(surface/self.width)) / B


@dataclass
class Backstepping:
    """Dynamic-surface backstepping with a filtered virtual yaw rate."""
    gain: float = 1.2
    coupling: float = .045
    tau: float = .6

    def reset(self):
        self.virtual = 0.

    def update(self, s, dt):
        # The guidance law supplies a clipped heading error divided by 4 s.
        heading_error = 4 * s["target_rate"]
        derivative = (s["target_rate"] - self.virtual) / self.tau
        e2 = self.virtual - s["rate"]
        self.virtual += dt * derivative
        return (derivative + self.gain*e2 + self.coupling*heading_error) / B


@dataclass
class Adaptive:
    """Estimate the unknown coefficient of yaw rate in dr/dt = a*r + b*u."""
    gamma: float = 1400.
    gain: float = 1.25

    def reset(self):
        self.a = 0.

    def update(self, s, dt):
        r = s["rate"]
        e = s["target_rate"] - r
        self.a = np.clip(self.a - dt*self.gamma*r*e, -.6, .6)
        return (self.gain*e - self.a*r) / B


@dataclass
class ESO(RateADRC):
    """Use measured rate for P feedback and only compensate the ESO disturbance."""
    def update(self, s, dt):
        super().update(s, dt)
        return (self.control_bandwidth*(s["target_rate"] - s["rate"])
                - self.disturbance) / self.b0


@dataclass
class DOB:
    """Low-pass filter the inverse nominal plant residual."""
    tau: float = .4
    gain: float = 1.1

    def reset(self):
        self.prev = None
        self.d = 0.

    def update(self, s, dt):
        r = s["rate"]
        if self.prev is not None:
            raw = (r - self.prev)/dt - B*s["rudder"]
            self.d += dt/(self.tau + dt)*(raw - self.d)
        self.prev = r
        return (self.gain*(s["target_rate"] - r) - self.d)/B


@dataclass
class NonlinearADRC(RateADRC):
    """Continuous fractional-power error feedback with a linear inner region."""
    alpha: float = .7
    threshold: float = .004

    def update(self, s, dt):
        super().update(s, dt)
        e = s["target_rate"] - self.rate
        fal = e * (max(abs(e), self.threshold) / self.threshold)**(self.alpha - 1)
        return (self.control_bandwidth*fal - self.disturbance)/self.b0
