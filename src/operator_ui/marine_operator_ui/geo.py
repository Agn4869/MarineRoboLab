# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Small WGS84/local-ENU conversions for the operator map boundary."""

import math


EARTH_RADIUS_M = 6378137.0


def enu_to_wgs84(
    east_m: float,
    north_m: float,
    origin_latitude_deg: float,
    origin_longitude_deg: float,
) -> tuple[float, float]:
    """Convert a small local ENU displacement to latitude and longitude."""
    _validate_origin(origin_latitude_deg, origin_longitude_deg)
    values = (east_m, north_m)
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError('ENU coordinates must be finite')
    origin_latitude_rad = math.radians(origin_latitude_deg)
    cosine = math.cos(origin_latitude_rad)
    if abs(cosine) <= 1e-12:
        raise ValueError('local ENU conversion is undefined at the poles')
    latitude_deg = origin_latitude_deg + math.degrees(
        float(north_m) / EARTH_RADIUS_M
    )
    longitude_deg = origin_longitude_deg + math.degrees(
        float(east_m) / (EARTH_RADIUS_M * cosine)
    )
    return latitude_deg, longitude_deg


def wgs84_to_enu(
    latitude_deg: float,
    longitude_deg: float,
    origin_latitude_deg: float,
    origin_longitude_deg: float,
) -> tuple[float, float]:
    """Convert latitude and longitude to a small local ENU displacement."""
    _validate_origin(origin_latitude_deg, origin_longitude_deg)
    _validate_latitude_longitude(latitude_deg, longitude_deg)
    origin_latitude_rad = math.radians(origin_latitude_deg)
    east_m = (
        math.radians(longitude_deg - origin_longitude_deg)
        * EARTH_RADIUS_M
        * math.cos(origin_latitude_rad)
    )
    north_m = (
        math.radians(latitude_deg - origin_latitude_deg)
        * EARTH_RADIUS_M
    )
    return east_m, north_m


def quaternion_to_heading_deg(
    x: float,
    y: float,
    z: float,
    w: float,
) -> float:
    """Convert a ROS ENU quaternion to compass heading in degrees."""
    values = tuple(float(value) for value in (x, y, z, w))
    if not all(math.isfinite(value) for value in values):
        raise ValueError('quaternion values must be finite')
    norm = math.sqrt(sum(value * value for value in values))
    if norm <= 1e-12:
        raise ValueError('quaternion norm must be positive')
    x, y, z, w = (value / norm for value in values)
    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)
    yaw_deg = math.degrees(math.atan2(sin_yaw, cos_yaw))
    return (90.0 - yaw_deg) % 360.0


def _validate_origin(latitude_deg: float, longitude_deg: float) -> None:
    _validate_latitude_longitude(latitude_deg, longitude_deg)


def _validate_latitude_longitude(
    latitude_deg: float,
    longitude_deg: float,
) -> None:
    values = (latitude_deg, longitude_deg)
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError('latitude and longitude must be finite')
    if not -90.0 <= float(latitude_deg) <= 90.0:
        raise ValueError('latitude must be within [-90, 90] degrees')
    if not -180.0 <= float(longitude_deg) <= 180.0:
        raise ValueError('longitude must be within [-180, 180] degrees')
