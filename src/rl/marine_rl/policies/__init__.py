# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Small deterministic policies used as reproducible baselines."""

from marine_rl.policies.baselines import (
    CooperativeTargetPolicy,
    DepthActuatorPolicy,
    DepthReferencePolicy,
)
from marine_rl.policies.td3 import BatchedTD3Policy

__all__ = [
    'BatchedTD3Policy',
    'CooperativeTargetPolicy',
    'DepthActuatorPolicy',
    'DepthReferencePolicy',
]
