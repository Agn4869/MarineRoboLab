# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Predictive controllers kept separate from classical control."""

from learning.control.shooting_mpc import (
    MPCReference3DOF,
    S175ShootingMPC,
    ShootingMPCConfig,
    ShootingMPCResult,
)

__all__ = [
    'MPCReference3DOF',
    'S175ShootingMPC',
    'ShootingMPCConfig',
    'ShootingMPCResult',
]
