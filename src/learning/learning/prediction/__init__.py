# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Predictors that preserve the common three-acceleration interface."""

from learning.prediction.model_package import AccelerationPackageMetadata
from learning.prediction.s175_parameter_model import (
    S175ParameterPackage3DOF,
)

__all__ = [
    'AccelerationPackageMetadata',
    'S175ParameterPackage3DOF',
]
