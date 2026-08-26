# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Tests for decoding the legacy six-vessel waypoint payload."""

import pytest

from simulation.nodes.legacy_waypoint_bridge_node import (
    decode_legacy_waypoints,
)


def test_decoder_reads_normal_vessel_blocks():
    """Explicit zero counts and waypoint triples should decode normally."""
    decoded = decode_legacy_waypoints(
        [2, 10, 20, 1.5, 30, 40, 2.0, 0],
        vessel_count=2,
    )

    assert len(decoded[0]) == 2
    assert decoded[0][1].north_m == pytest.approx(30.0)
    assert decoded[0][1].east_m == pytest.approx(40.0)
    assert decoded[1] == ()


def test_decoder_accepts_legacy_empty_placeholder():
    """A trailing count-one placeholder should represent an empty vessel."""
    decoded = decode_legacy_waypoints(
        [1, 10, 20, 1.5, 1],
        vessel_count=2,
    )

    assert len(decoded[0]) == 1
    assert decoded[1] == ()


def test_decoder_rejects_malformed_payload():
    """Incomplete waypoint triples should be rejected."""
    with pytest.raises(ValueError, match='malformed'):
        decode_legacy_waypoints([2, 10.0], vessel_count=1)
