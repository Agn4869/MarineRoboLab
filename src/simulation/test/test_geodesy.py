# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for local WGS84 and NED coordinate conversion."""

import numpy as np
import pytest

from simulation.core.geodesy import (
    geodetic_to_ned,
    GeodeticOrigin,
    ned_to_geodetic,
)


def test_geodetic_round_trip_restores_position():
    """A local NED round trip should preserve latitude and longitude."""
    origin = GeodeticOrigin(31.2, 121.5, 5.0)
    geodetic = np.array([31.2005, 121.5007, 2.0])

    position_ned = geodetic_to_ned(*geodetic, origin)
    restored = ned_to_geodetic(position_ned, origin)

    np.testing.assert_allclose(restored, geodetic, atol=1e-10)
    assert position_ned[0] > 0.0
    assert position_ned[1] > 0.0
    assert position_ned[2] == pytest.approx(3.0)


def test_invalid_geodetic_origin_is_rejected():
    """Latitude outside WGS84 limits should be rejected."""
    with pytest.raises(ValueError, match='latitude'):
        GeodeticOrigin(91.0, 0.0)
