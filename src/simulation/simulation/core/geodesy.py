# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Local WGS84 geodetic and NED coordinate conversions."""

from dataclasses import dataclass
import math

import numpy as np

from simulation.core.validation import (
    validated_scalar,
    validated_vector,
)


WGS84_SEMI_MAJOR_AXIS_M = 6378137.0
WGS84_ECCENTRICITY_SQUARED = 6.69437999014e-3


@dataclass(frozen=True)
class GeodeticOrigin:
    """Define the WGS84 origin of one local NED coordinate frame."""

    latitude_deg: float
    longitude_deg: float
    altitude_m: float = 0.0

    def __post_init__(self):
        """Validate the geodetic origin."""
        _validate_geodetic(
            self.latitude_deg,
            self.longitude_deg,
            self.altitude_m,
        )


def _validate_geodetic(latitude_deg, longitude_deg, altitude_m):
    latitude = validated_scalar(latitude_deg, 'latitude_deg')
    longitude = validated_scalar(longitude_deg, 'longitude_deg')
    altitude = validated_scalar(altitude_m, 'altitude_m')
    if not -90.0 <= latitude <= 90.0:
        raise ValueError('latitude_deg must be in [-90, 90]')
    if not -180.0 <= longitude <= 180.0:
        raise ValueError('longitude_deg must be in [-180, 180]')
    return latitude, longitude, altitude


def _curvature_radii(latitude_rad):
    sin_latitude = math.sin(latitude_rad)
    denominator = math.sqrt(
        1.0
        - WGS84_ECCENTRICITY_SQUARED * sin_latitude**2
    )
    prime_vertical_radius = WGS84_SEMI_MAJOR_AXIS_M / denominator
    meridian_radius = (
        WGS84_SEMI_MAJOR_AXIS_M
        * (1.0 - WGS84_ECCENTRICITY_SQUARED)
        / denominator**3
    )
    return meridian_radius, prime_vertical_radius


def geodetic_to_ned(
    latitude_deg,
    longitude_deg,
    altitude_m,
    origin,
):
    """Convert one nearby WGS84 position to local [north, east, down]."""
    if not isinstance(origin, GeodeticOrigin):
        raise TypeError('origin must be a GeodeticOrigin')

    latitude, longitude, altitude = _validate_geodetic(
        latitude_deg,
        longitude_deg,
        altitude_m,
    )

    origin_latitude = math.radians(origin.latitude_deg)
    latitude_change = math.radians(
        latitude - origin.latitude_deg
    )
    longitude_change = math.radians(
        longitude - origin.longitude_deg
    )
    meridian_radius, prime_vertical_radius = _curvature_radii(
        origin_latitude
    )

    north = (
        meridian_radius + origin.altitude_m
    ) * latitude_change
    east_scale = (
        prime_vertical_radius + origin.altitude_m
    ) * math.cos(origin_latitude)
    if abs(east_scale) < 1e-9:
        raise ValueError('local east conversion is undefined at the poles')
    east = east_scale * longitude_change
    down = origin.altitude_m - altitude

    return np.array([north, east, down], dtype=float)


def ned_to_geodetic(position_ned, origin):
    """Convert local [north, east, down] to a nearby WGS84 position."""
    if not isinstance(origin, GeodeticOrigin):
        raise TypeError('origin must be a GeodeticOrigin')

    position = validated_vector(
        position_ned,
        3,
        'position_ned',
    )

    origin_latitude = math.radians(origin.latitude_deg)
    meridian_radius, prime_vertical_radius = _curvature_radii(
        origin_latitude
    )
    east_scale = (
        prime_vertical_radius + origin.altitude_m
    ) * math.cos(origin_latitude)
    if abs(east_scale) < 1e-9:
        raise ValueError('local east conversion is undefined at the poles')

    latitude = origin.latitude_deg + math.degrees(
        position[0] / (meridian_radius + origin.altitude_m)
    )
    longitude = origin.longitude_deg + math.degrees(
        position[1] / east_scale
    )
    altitude = origin.altitude_m - position[2]

    return np.array([latitude, longitude, altitude], dtype=float)
