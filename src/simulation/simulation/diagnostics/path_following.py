# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Summarize path-following arrays and identify common control issues."""

from dataclasses import asdict, dataclass
import math

import numpy as np


@dataclass(frozen=True)
class PathFollowingThresholds:
    """Store first-pass warning thresholds for one vessel experiment."""

    max_abs_surge_m_s: float = 5.0
    max_abs_sway_m_s: float = 3.0
    max_abs_yaw_rate_rad_s: float = 2.0
    max_abs_cross_track_m: float = 8.0
    rudder_saturation_ratio: float = 0.25


@dataclass(frozen=True)
class DiagnosticFinding:
    """Describe one diagnostic result."""

    severity: str
    code: str
    message: str


def summarize_path_following(
    result,
    rudder_limit_rad=None,
    thresholds=None,
):
    """Return metrics and findings from an example result dictionary."""
    active_thresholds = thresholds or PathFollowingThresholds()
    velocity = np.asarray(result.get('velocity_frd', []), dtype=float)
    cross_track = np.asarray(
        result.get('cross_track_error_m', []),
        dtype=float,
    )
    rudder = np.asarray(
        result.get('rudder_angle_rad', []),
        dtype=float,
    )
    time = np.asarray(result.get('time_s', []), dtype=float)

    if velocity.size == 0:
        velocity = np.empty((0, 3), dtype=float)
    if velocity.ndim != 2 or velocity.shape[1] != 3:
        raise ValueError('velocity_frd history must have shape (N, 3)')

    arrays = (velocity, cross_track, rudder, time)
    nonfinite = any(
        array.size > 0 and not np.all(np.isfinite(array))
        for array in arrays
    )
    max_velocity = (
        np.max(np.abs(velocity), axis=0)
        if len(velocity) > 0
        else np.zeros(3)
    )
    max_cross_track = (
        float(np.max(np.abs(cross_track)))
        if cross_track.size > 0
        else 0.0
    )
    rms_cross_track = (
        float(np.sqrt(np.mean(cross_track**2)))
        if cross_track.size > 0
        else 0.0
    )

    saturation_ratio = 0.0
    if rudder_limit_rad is not None and rudder.size > 0:
        if not math.isfinite(float(rudder_limit_rad)):
            raise ValueError('rudder_limit_rad must be finite')
        if rudder_limit_rad <= 0.0:
            raise ValueError('rudder_limit_rad must be positive')
        threshold = 0.995 * float(rudder_limit_rad)
        saturation_ratio = float(np.mean(np.abs(rudder) >= threshold))

    metrics = {
        'sample_count': int(len(time)),
        'duration_s': float(time[-1]) if time.size > 0 else 0.0,
        'finished': bool(result.get('finished', False)),
        'termination_reason': result.get('termination_reason', ''),
        'max_abs_surge_m_s': float(max_velocity[0]),
        'max_abs_sway_m_s': float(max_velocity[1]),
        'max_abs_yaw_rate_rad_s': float(max_velocity[2]),
        'max_abs_cross_track_m': max_cross_track,
        'rms_cross_track_m': rms_cross_track,
        'rudder_saturation_ratio': saturation_ratio,
        'nonfinite_detected': nonfinite,
    }
    findings = _findings(metrics, active_thresholds)
    return {
        'metrics': metrics,
        'findings': [asdict(finding) for finding in findings],
    }


def _findings(metrics, thresholds):
    findings = []
    if metrics['nonfinite_detected']:
        findings.append(DiagnosticFinding(
            'fail',
            'nonfinite',
            'History contains NaN or Inf values.',
        ))

    checks = (
        (
            'max_abs_surge_m_s',
            thresholds.max_abs_surge_m_s,
            'surge_limit',
        ),
        (
            'max_abs_sway_m_s',
            thresholds.max_abs_sway_m_s,
            'sway_limit',
        ),
        (
            'max_abs_yaw_rate_rad_s',
            thresholds.max_abs_yaw_rate_rad_s,
            'yaw_rate_limit',
        ),
        (
            'max_abs_cross_track_m',
            thresholds.max_abs_cross_track_m,
            'cross_track',
        ),
    )
    for key, limit, code in checks:
        if metrics[key] > limit:
            findings.append(DiagnosticFinding(
                'warn',
                code,
                f'{key}={metrics[key]:.3f} exceeds {limit:.3f}.',
            ))

    if (
        metrics['rudder_saturation_ratio']
        > thresholds.rudder_saturation_ratio
    ):
        findings.append(DiagnosticFinding(
            'warn',
            'rudder_saturation',
            'Rudder remains near its limit for too much of the mission.',
        ))
    if not metrics['finished']:
        findings.append(DiagnosticFinding(
            'warn',
            'not_finished',
            'Mission ended before the final waypoint was completed.',
        ))
    if not findings:
        findings.append(DiagnosticFinding(
            'ok',
            'stable',
            'No configured warning threshold was exceeded.',
        ))
    return findings
