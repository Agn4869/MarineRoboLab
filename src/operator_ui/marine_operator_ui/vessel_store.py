# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Thread-safe, ROS-independent multi-vessel telemetry storage."""

from collections import deque
from dataclasses import dataclass
import math
import threading
import time


@dataclass(frozen=True)
class VesselTelemetry:
    """Describe one vessel state at the browser-map boundary."""

    vessel_id: str
    latitude_deg: float
    longitude_deg: float
    heading_deg: float
    speed_m_s: float
    received_time_s: float

    def __post_init__(self) -> None:
        """Validate and normalize the displayed state."""
        vessel_id = str(self.vessel_id).strip()
        if not vessel_id:
            raise ValueError('vessel_id must not be empty')
        values = (
            self.latitude_deg,
            self.longitude_deg,
            self.heading_deg,
            self.speed_m_s,
            self.received_time_s,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('vessel telemetry values must be finite')
        if not -90.0 <= self.latitude_deg <= 90.0:
            raise ValueError('latitude_deg is outside [-90, 90]')
        if not -180.0 <= self.longitude_deg <= 180.0:
            raise ValueError('longitude_deg is outside [-180, 180]')
        if self.speed_m_s < 0.0:
            raise ValueError('speed_m_s must be non-negative')
        object.__setattr__(self, 'vessel_id', vessel_id)
        object.__setattr__(self, 'heading_deg', self.heading_deg % 360.0)


class VesselStore:
    """Keep current states and bounded tracks for arbitrary vessel IDs."""

    def __init__(
        self,
        max_track_points: int = 200,
        track_reset_gap_s: float = 10.0,
    ) -> None:
        if not isinstance(max_track_points, int) or max_track_points <= 0:
            raise ValueError('max_track_points must be a positive integer')
        if (
            not math.isfinite(float(track_reset_gap_s))
            or track_reset_gap_s <= 0.0
        ):
            raise ValueError('track_reset_gap_s must be positive')
        self.max_track_points = max_track_points
        self.track_reset_gap_s = float(track_reset_gap_s)
        self._states: dict[str, VesselTelemetry] = {}
        self._tracks: dict[str, deque[tuple[float, float]]] = {}
        self._lock = threading.RLock()

    def update(self, telemetry: VesselTelemetry) -> None:
        """Store one state and append a changed longitude-latitude point."""
        if not isinstance(telemetry, VesselTelemetry):
            raise TypeError('telemetry must be VesselTelemetry')
        point = (telemetry.longitude_deg, telemetry.latitude_deg)
        with self._lock:
            track = self._tracks.setdefault(
                telemetry.vessel_id,
                deque(maxlen=self.max_track_points),
            )
            previous = self._states.get(telemetry.vessel_id)
            if (
                previous is not None
                and telemetry.received_time_s - previous.received_time_s
                > self.track_reset_gap_s
            ):
                track.clear()
            if not track or track[-1] != point:
                track.append(point)
            self._states[telemetry.vessel_id] = telemetry

    def state(self, vessel_id: str) -> VesselTelemetry | None:
        """Return the latest state for one vessel."""
        with self._lock:
            return self._states.get(vessel_id)

    def snapshot(self, now_s: float | None = None) -> list[dict]:
        """Return a JSON-ready, deterministic snapshot of all vessels."""
        if now_s is None:
            now_s = time.time()
        if not math.isfinite(float(now_s)):
            raise ValueError('now_s must be finite')
        with self._lock:
            result = []
            for vessel_id in sorted(self._states):
                state = self._states[vessel_id]
                result.append({
                    'vessel_id': state.vessel_id,
                    'latitude_deg': state.latitude_deg,
                    'longitude_deg': state.longitude_deg,
                    'heading_deg': state.heading_deg,
                    'speed_m_s': state.speed_m_s,
                    'age_s': max(0.0, float(now_s) - state.received_time_s),
                    'track': [list(point) for point in self._tracks[vessel_id]],
                })
            return result
