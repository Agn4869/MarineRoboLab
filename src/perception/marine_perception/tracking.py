# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Small nearest-neighbour tracker for fused obstacle measurements."""

from dataclasses import dataclass
import math

from marine_perception.fusion import FusedDetection
from marine_perception.observation import ObstacleObservation
import numpy as np


@dataclass
class _Track:
    track_id: int
    class_name: str
    confidence: float
    position: np.ndarray
    velocity: np.ndarray
    size: np.ndarray
    source_mask: object
    medium: object
    stamp_seconds: float


class NearestNeighborTracker:
    """Track same-class detections with bounded nearest-neighbour matching."""

    def __init__(
        self,
        *,
        match_distance: float = 2.0,
        hold_time: float = 1.5,
        position_alpha: float = 0.6,
        velocity_alpha: float = 0.5,
    ) -> None:
        if match_distance <= 0.0 or hold_time < 0.0:
            raise ValueError('tracker distances and times must be valid')
        if not 0.0 < position_alpha <= 1.0:
            raise ValueError('position_alpha must be within (0, 1]')
        if not 0.0 < velocity_alpha <= 1.0:
            raise ValueError('velocity_alpha must be within (0, 1]')
        self.match_distance = float(match_distance)
        self.hold_time = float(hold_time)
        self.position_alpha = float(position_alpha)
        self.velocity_alpha = float(velocity_alpha)
        self._tracks: list[_Track] = []
        self._next_track_id = 1
        self._latest_stamp = float('-inf')

    def reset(self) -> None:
        """Forget all tracks while keeping IDs monotonic."""
        self._tracks.clear()
        self._latest_stamp = float('-inf')

    def update(
        self,
        detections: list[FusedDetection],
        stamp_seconds: float,
    ) -> list[ObstacleObservation]:
        """Update tracks and return the active obstacle observations."""
        stamp_seconds = float(stamp_seconds)
        if not math.isfinite(stamp_seconds):
            raise ValueError('stamp_seconds must be finite')
        if stamp_seconds + 0.1 < self._latest_stamp:
            self.reset()
        self._latest_stamp = stamp_seconds
        self._tracks = [
            track
            for track in self._tracks
            if stamp_seconds - track.stamp_seconds <= self.hold_time
        ]

        candidates = []
        for track_index, track in enumerate(self._tracks):
            for detection_index, detection in enumerate(detections):
                if track.class_name != detection.class_name:
                    continue
                position = np.asarray(detection.position_m, dtype=np.float64)
                distance = float(np.linalg.norm(track.position[:2] - position[:2]))
                if distance <= self.match_distance:
                    candidates.append((distance, track_index, detection_index))

        used_tracks = set()
        used_detections = set()
        for _, track_index, detection_index in sorted(candidates):
            if track_index in used_tracks or detection_index in used_detections:
                continue
            track = self._tracks[track_index]
            detection = detections[detection_index]
            measurement = np.asarray(detection.position_m, dtype=np.float64)
            delta_time = stamp_seconds - track.stamp_seconds
            if delta_time > 1e-6:
                measured_velocity = (measurement - track.position) / delta_time
                track.velocity = (
                    (1.0 - self.velocity_alpha) * track.velocity
                    + self.velocity_alpha * measured_velocity
                )
            track.position = (
                (1.0 - self.position_alpha) * track.position
                + self.position_alpha * measurement
            )
            track.size = np.asarray(detection.size_m, dtype=np.float64)
            track.confidence = detection.confidence
            track.source_mask = detection.source_mask
            track.medium = detection.medium
            track.stamp_seconds = stamp_seconds
            used_tracks.add(track_index)
            used_detections.add(detection_index)

        for detection_index, detection in enumerate(detections):
            if detection_index in used_detections:
                continue
            self._tracks.append(_Track(
                track_id=self._next_track_id,
                class_name=detection.class_name,
                confidence=detection.confidence,
                position=np.asarray(detection.position_m, dtype=np.float64),
                velocity=np.zeros(3, dtype=np.float64),
                size=np.asarray(detection.size_m, dtype=np.float64),
                source_mask=detection.source_mask,
                medium=detection.medium,
                stamp_seconds=stamp_seconds,
            ))
            self._next_track_id += 1

        return [self._to_observation(track) for track in self._tracks]

    @staticmethod
    def _to_observation(track: _Track) -> ObstacleObservation:
        planar_range = float(np.linalg.norm(track.position[:2]))
        return ObstacleObservation(
            track_id=track.track_id,
            class_name=track.class_name,
            classification_confidence=track.confidence,
            existence_probability=track.confidence,
            position_m=tuple(float(value) for value in track.position),
            velocity_m_s=tuple(float(value) for value in track.velocity),
            size_m=tuple(float(value) for value in track.size),
            range_m=planar_range,
            bearing_rad=float(math.atan2(track.position[1], track.position[0])),
            source_mask=track.source_mask,
            medium=track.medium,
        )
