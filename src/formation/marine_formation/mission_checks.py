# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Mission geometry checks for formation and coverage planning."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class PointNE:
    """Store a 2D point in local north-east coordinates."""

    north_m: float
    east_m: float

    def __post_init__(self):
        """Reject non-finite coordinates."""
        if not math.isfinite(self.north_m) or not math.isfinite(self.east_m):
            raise ValueError('point coordinates must be finite')


@dataclass(frozen=True)
class PlatformCapability:
    """Store platform limits relevant to route feasibility checks."""

    minimum_turn_radius_m: float
    swath_width_m: float | None = None
    required_overlap_ratio: float = 0.0

    def __post_init__(self):
        """Validate platform limits."""
        if not math.isfinite(self.minimum_turn_radius_m):
            raise ValueError('minimum_turn_radius_m must be finite')
        if self.minimum_turn_radius_m < 0.0:
            raise ValueError('minimum_turn_radius_m must be non-negative')
        if self.swath_width_m is not None:
            if not math.isfinite(self.swath_width_m):
                raise ValueError('swath_width_m must be finite')
            if self.swath_width_m <= 0.0:
                raise ValueError('swath_width_m must be positive')
        if not 0.0 <= self.required_overlap_ratio < 1.0:
            raise ValueError('required_overlap_ratio must be in [0, 1)')


@dataclass(frozen=True)
class Geofence:
    """Store one allowed polygon and optional exclusion polygons."""

    boundary: tuple[PointNE, ...]
    exclusions: tuple[tuple[PointNE, ...], ...] = ()

    def __post_init__(self):
        """Validate polygon sizes."""
        boundary = tuple(_point(point) for point in self.boundary)
        if len(boundary) < 3:
            raise ValueError('boundary must contain at least three points')
        exclusions = tuple(
            tuple(_point(point) for point in polygon)
            for polygon in self.exclusions
        )
        if any(len(polygon) < 3 for polygon in exclusions):
            raise ValueError('each exclusion polygon needs at least three points')
        object.__setattr__(self, 'boundary', boundary)
        object.__setattr__(self, 'exclusions', exclusions)

    def contains(self, point):
        """Return whether a point is inside the allowed area."""
        candidate = _point(point)
        if not _point_in_polygon(candidate, self.boundary):
            return False
        return not any(
            _point_in_polygon(candidate, polygon)
            for polygon in self.exclusions
        )


@dataclass(frozen=True)
class PathAuditIssue:
    """Describe one route-planning issue."""

    code: str
    message: str
    index: int | None = None


@dataclass(frozen=True)
class SegmentIntersection:
    """Describe a crossing between two path segments."""

    first_segment: int
    second_segment: int


def smooth_path_chaikin(points, refinements=1):
    """Return a corner-cut path with endpoints preserved."""
    path = [_point(point) for point in points]
    if refinements < 0:
        raise ValueError('refinements must be non-negative')
    if len(path) < 3 or refinements == 0:
        return path
    for _ in range(refinements):
        next_path = [path[0]]
        for first, second in zip(path[:-1], path[1:]):
            next_path.append(_mix(first, second, 0.25))
            next_path.append(_mix(first, second, 0.75))
        next_path.append(path[-1])
        path = next_path
    return path


def find_self_intersections(points):
    """Return non-adjacent segment crossings in a polyline."""
    path = [_point(point) for point in points]
    intersections = []
    for first_index in range(len(path) - 1):
        for second_index in range(first_index + 2, len(path) - 1):
            closes_polyline = path[0] == path[-1]
            if closes_polyline and first_index == 0 and second_index == len(path) - 2:
                continue
            if _segments_intersect(
                path[first_index],
                path[first_index + 1],
                path[second_index],
                path[second_index + 1],
            ):
                intersections.append(SegmentIntersection(
                    first_index,
                    second_index,
                ))
    return intersections


def audit_path(points, *, geofence=None, platform=None):
    """Check path geometry, geofence membership and platform limits."""
    path = [_point(point) for point in points]
    if len(path) < 2:
        raise ValueError('path needs at least two points')
    issues = []
    for crossing in find_self_intersections(path):
        issues.append(PathAuditIssue(
            'self_intersection',
            f'segments {crossing.first_segment} and '
            f'{crossing.second_segment} cross',
            crossing.first_segment,
        ))
    if geofence is not None:
        issues.extend(_audit_geofence(path, geofence))
    if platform is not None:
        issues.extend(_audit_turn_radius(path, platform))
        issues.extend(_audit_coverage_spacing(path, platform))
    return issues


def _audit_geofence(path, geofence):
    issues = []
    for index, point in enumerate(path):
        if not geofence.contains(point):
            issues.append(PathAuditIssue(
                'geofence_point',
                'waypoint is outside allowed geofence or inside exclusion',
                index,
            ))
    polygons = (geofence.boundary, *geofence.exclusions)
    for index, (first, second) in enumerate(zip(path[:-1], path[1:])):
        for polygon in polygons:
            for edge_first, edge_second in _polygon_edges(polygon):
                if _segments_intersect(first, second, edge_first, edge_second):
                    if first in (edge_first, edge_second):
                        continue
                    if second in (edge_first, edge_second):
                        continue
                    issues.append(PathAuditIssue(
                        'geofence_segment',
                        'path segment crosses a geofence boundary',
                        index,
                    ))
                    return issues
    return issues


def _audit_turn_radius(path, platform):
    issues = []
    if platform.minimum_turn_radius_m <= 0.0:
        return issues
    for index in range(1, len(path) - 1):
        previous = _vector(path[index], path[index - 1])
        following = _vector(path[index], path[index + 1])
        previous_length = _norm(previous)
        following_length = _norm(following)
        if previous_length <= 1e-9 or following_length <= 1e-9:
            issues.append(PathAuditIssue(
                'zero_length_segment',
                'adjacent waypoints are duplicated',
                index,
            ))
            continue
        angle = _angle_between(previous, following)
        if angle <= math.radians(1.0):
            continue
        available_radius = min(previous_length, following_length) / max(
            math.tan(angle / 2.0),
            1e-9,
        )
        if available_radius < platform.minimum_turn_radius_m:
            issues.append(PathAuditIssue(
                'turn_radius',
                'corner is too tight for platform minimum turn radius',
                index,
            ))
    return issues


def _audit_coverage_spacing(path, platform):
    if platform.swath_width_m is None or len(path) < 4:
        return []
    effective_width = platform.swath_width_m * (
        1.0 - platform.required_overlap_ratio
    )
    issues = []
    segments = list(zip(path[:-1], path[1:]))
    for index, current in enumerate(segments):
        candidate_indexes = (index + 1, index + 2)
        for candidate_index in candidate_indexes:
            if candidate_index >= len(segments):
                continue
            following = segments[candidate_index]
            if not _is_opposite_parallel(current, following):
                continue
            spacing = _line_distance(current, following[0])
            if spacing > effective_width:
                issues.append(PathAuditIssue(
                    'coverage_gap',
                    'adjacent survey passes exceed effective swath width',
                    index,
                ))
            break
    return issues


def _point(value):
    if isinstance(value, PointNE):
        return value
    return PointNE(float(value[0]), float(value[1]))


def _mix(first, second, ratio):
    return PointNE(
        first.north_m + ratio * (second.north_m - first.north_m),
        first.east_m + ratio * (second.east_m - first.east_m),
    )


def _vector(first, second):
    return (
        second.north_m - first.north_m,
        second.east_m - first.east_m,
    )


def _norm(vector):
    return math.hypot(vector[0], vector[1])


def _angle_between(first, second):
    denominator = _norm(first) * _norm(second)
    if denominator <= 1e-12:
        return 0.0
    cosine = max(-1.0, min(1.0, _dot(first, second) / denominator))
    return math.acos(cosine)


def _dot(first, second):
    return first[0] * second[0] + first[1] * second[1]


def _cross(first, second):
    return first[0] * second[1] - first[1] * second[0]


def _orientation(a, b, c):
    value = _cross(_vector(a, b), _vector(a, c))
    if abs(value) <= 1e-9:
        return 0
    return 1 if value > 0.0 else -1


def _on_segment(a, b, c):
    return (
        min(a.north_m, c.north_m) - 1e-9 <= b.north_m
        <= max(a.north_m, c.north_m) + 1e-9
        and min(a.east_m, c.east_m) - 1e-9 <= b.east_m
        <= max(a.east_m, c.east_m) + 1e-9
    )


def _segments_intersect(a, b, c, d):
    o1 = _orientation(a, b, c)
    o2 = _orientation(a, b, d)
    o3 = _orientation(c, d, a)
    o4 = _orientation(c, d, b)
    if o1 != o2 and o3 != o4:
        return True
    return (
        (o1 == 0 and _on_segment(a, c, b))
        or (o2 == 0 and _on_segment(a, d, b))
        or (o3 == 0 and _on_segment(c, a, d))
        or (o4 == 0 and _on_segment(c, b, d))
    )


def _point_in_polygon(point, polygon):
    inside = False
    j = len(polygon) - 1
    for i, current in enumerate(polygon):
        previous = polygon[j]
        if ((current.east_m > point.east_m)
                != (previous.east_m > point.east_m)):
            slope = (
                (previous.north_m - current.north_m)
                / (previous.east_m - current.east_m)
            )
            north_at_east = slope * (point.east_m - current.east_m) + current.north_m
            if point.north_m < north_at_east:
                inside = not inside
        j = i
    return inside


def _polygon_edges(polygon):
    for index, point in enumerate(polygon):
        yield point, polygon[(index + 1) % len(polygon)]


def _is_opposite_parallel(first, second):
    first_vector = _vector(first[0], first[1])
    second_vector = _vector(second[0], second[1])
    if _norm(first_vector) <= 1e-9 or _norm(second_vector) <= 1e-9:
        return False
    angle = _angle_between(first_vector, second_vector)
    return abs(angle - math.pi) <= math.radians(10.0)


def _line_distance(segment, point):
    vector = _vector(segment[0], segment[1])
    point_vector = _vector(segment[0], point)
    return abs(_cross(vector, point_vector)) / _norm(vector)