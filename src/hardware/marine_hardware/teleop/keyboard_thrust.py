# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Map terminal keys to bounded twin-thruster commands."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ManualThrustCommand:
    """Store one manual left/right thrust command."""

    left_n: float
    right_n: float
    label: str
    should_quit: bool = False


class KeyboardThrustMapper:
    """Convert familiar WASD keys into differential thrust."""

    def __init__(
        self,
        *,
        forward_thrust_n: float = 3000.0,
        turn_thrust_n: float = 1500.0,
        maximum_thrust_n: float = 3000.0,
    ) -> None:
        values = (
            forward_thrust_n,
            turn_thrust_n,
            maximum_thrust_n,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('thrust values must be finite')
        if forward_thrust_n < 0.0 or turn_thrust_n < 0.0:
            raise ValueError('configured thrust magnitudes must be non-negative')
        if maximum_thrust_n <= 0.0:
            raise ValueError('maximum_thrust_n must be positive')
        self.forward_thrust_n = min(
            float(forward_thrust_n),
            float(maximum_thrust_n),
        )
        self.turn_thrust_n = min(
            float(turn_thrust_n),
            float(maximum_thrust_n),
        )

    def command_for_key(self, key: str) -> ManualThrustCommand | None:
        """Return a command for one key, or None for an unhandled key."""
        normalized = str(key).lower()
        forward = self.forward_thrust_n
        turn = self.turn_thrust_n
        commands = {
            'w': ManualThrustCommand(forward, forward, 'forward'),
            's': ManualThrustCommand(-forward, -forward, 'backward'),
            'a': ManualThrustCommand(-turn, turn, 'turn left'),
            'd': ManualThrustCommand(turn, -turn, 'turn right'),
            ' ': ManualThrustCommand(0.0, 0.0, 'stop'),
            'q': ManualThrustCommand(0.0, 0.0, 'stop and quit', True),
        }
        return commands.get(normalized)
