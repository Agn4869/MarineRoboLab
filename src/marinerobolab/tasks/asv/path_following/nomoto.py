"""First-order yaw dynamics from Xu et al. (2021), Eq. (20)."""
from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class Nomoto:
    """Constant surge and sway. K in 1/s, T in s, yaw bias in rad/s."""

    K: float
    T: float
    bias: float = 0.0

    def __post_init__(self):
        if not all(map(isfinite, (self.K, self.T, self.bias))) or self.T <= 0:
            raise ValueError("Expected finite parameters and T > 0")

    def acceleration(self, velocity, command):
        r = velocity[2]
        return 0., 0., (self.K * command.rudder_angle_rad + self.bias - r) / self.T
