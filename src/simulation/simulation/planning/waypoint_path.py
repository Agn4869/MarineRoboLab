# Copyright 2026 WangHR
# Licensed under the MIT License.

"""
Define waypoint paths and track the current segment in local NED coordinates.

在本地 NED 坐标系中定义航点路径，并跟踪当前航段。
"""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class Waypoint:
    """
    Describe one local NED waypoint and its arrival conditions.

    描述一个本地 NED 航点及其到达条件。
    """

    north_m: float
    east_m: float
    desired_speed_m_s: float = 1.0
    acceptance_radius_m: float = 2.0

    def __post_init__(self):
        """
        Validate waypoint units and limits.

        校验航点各数值的单位约束和取值范围。
        """
        values = (
            self.north_m,
            self.east_m,
            self.desired_speed_m_s,
            self.acceptance_radius_m,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('waypoint values must be finite')
        if self.desired_speed_m_s < 0.0:
            raise ValueError('desired_speed_m_s must be non-negative')
        if self.acceptance_radius_m <= 0.0:
            raise ValueError('acceptance_radius_m must be positive')

    @property
    def position_ne(self):
        """
        Return the horizontal NED position ``[north, east]``.

        返回水平 NED 位置 ``[北向, 东向]``。
        """
        return np.array([self.north_m, self.east_m], dtype=float)


@dataclass(frozen=True)
class PathSegment:
    """
    Describe one directed segment between two waypoints.

    描述两个航点之间的一条有向航段。
    """

    start: Waypoint
    end: Waypoint

    @property
    def length_m(self):
        """
        Return the segment length in metres.

        返回航段长度，单位为米。
        """
        return float(np.linalg.norm(
            self.end.position_ne - self.start.position_ne
        ))

    def along_track_distance_to_target(self, position_ne):
        """
        Return the signed along-track distance to the target line.

        返回沿航段方向到目标线的有符号剩余距离。
        """
        position = _position_ne(position_ne)
        displacement = self.end.position_ne - self.start.position_ne
        unit_tangent = displacement / self.length_m
        target_offset = self.end.position_ne - position
        # 将“当前位置到终点”的向量投影到航段切向；越过终点线后为负值。
        # Project the target offset onto the segment tangent; the value
        # becomes negative after the vessel crosses the target line.
        return float(np.dot(target_offset, unit_tangent))


class WaypointPath:
    """
    Store immutable path geometry without tracking mutable progress.

    保存不可变的路径几何信息，但不记录可变的跟踪进度。
    """

    def __init__(self, waypoints):
        """
        Create a path containing at least one directed segment.

        创建一条至少包含一个有向航段的路径。
        """
        self._waypoints = tuple(waypoints)
        if len(self._waypoints) < 2:
            raise ValueError('a waypoint path requires at least two points')
        if not all(
            isinstance(waypoint, Waypoint)
            for waypoint in self._waypoints
        ):
            raise TypeError('all path entries must be Waypoint objects')

        for index in range(len(self._waypoints) - 1):
            if self.segment(index).length_m <= 0.0:
                raise ValueError('consecutive waypoints must be different')

    @property
    def waypoints(self):
        """
        Return the immutable waypoint sequence.

        返回不可变的航点序列。
        """
        return self._waypoints

    @property
    def segment_count(self):
        """
        Return the number of directed path segments.

        返回有向航段的数量。
        """
        return len(self._waypoints) - 1

    def segment(self, index):
        """
        Return one path segment by zero-based index.

        根据从零开始的索引返回一条航段。
        """
        if not 0 <= int(index) < self.segment_count:
            raise IndexError('segment index is outside the path')
        return PathSegment(
            start=self._waypoints[int(index)],
            end=self._waypoints[int(index) + 1],
        )


class WaypointTracker:
    """
    Track the active path segment and waypoint-arrival transitions.

    本类只管理“当前应跟踪哪一段路径”，不保存或推进船舶模型状态。
    This class only manages which segment is active; it neither stores nor
    advances the vessel-model state.

    跟踪当前活动航段，并处理航点到达后的航段切换。
    """

    def __init__(self, path, switch_distance_m=4.0):
        """
        Start tracking with an arrival circle and switch-line distance.

        使用到达圆和切换线距离开始跟踪路径。
        """
        if not isinstance(path, WaypointPath):
            raise TypeError('path must be a WaypointPath')
        if not math.isfinite(float(switch_distance_m)):
            raise ValueError('switch_distance_m must be finite')
        if switch_distance_m < 0.0:
            raise ValueError('switch_distance_m must be non-negative')

        self.path = path
        self.switch_distance_m = float(switch_distance_m)
        self.segment_index = 0
        self.finished = False

    @property
    def current_segment(self):
        """
        Return the active segment, or the final segment when finished.

        返回活动航段；任务结束后仍返回最后一段。
        """
        index = min(self.segment_index, self.path.segment_count - 1)
        return self.path.segment(index)

    @property
    def current_target(self):
        """
        Return the endpoint of the active segment, i.e. the current target.

        返回活动航段的终点，即当前目标航点。
        """
        return self.current_segment.end

    def reset(self):
        """
        Return tracking progress to the first segment.

        将跟踪进度重置到第一条航段。
        """
        self.segment_index = 0
        self.finished = False

    def distance_to_target(self, position_ne):
        """
        Return the Euclidean distance to the active target waypoint.

        返回当前位置到当前目标航点的欧氏距离。
        """
        position = _position_ne(position_ne)
        return float(np.linalg.norm(
            self.current_target.position_ne - position
        ))

    def along_track_distance_to_target(self, position_ne):
        """
        Return the signed along-track distance ``xe`` to the target line.

        返回 Simulink 风格的目标线有符号纵向距离 ``xe``。
        """
        return self.current_segment.along_track_distance_to_target(
            position_ne
        )

    def update(self, position_ne):
        """
        Advance past segments reached by an arrival circle or switch line.

        到达航点圆或切换线后，将活动目标推进到下一航段。
        """
        if self.finished:
            return False

        position = _position_ne(position_ne)
        advanced = False

        while not self.finished:
            target = self.current_target
            distance = float(np.linalg.norm(
                target.position_ne - position
            ))
            along_track_distance = (
                self.along_track_distance_to_target(position)
            )
            reached_arrival_circle = (
                distance <= target.acceptance_radius_m
            )
            reached_switch_line = (
                along_track_distance <= self.switch_distance_m
            )

            # 两种条件满足任意一种就切段：靠近航点，或已接近/越过终点法线。
            # Switch when either condition is met: entering the arrival
            # circle, or approaching/crossing the target's normal line.
            if not reached_arrival_circle and not reached_switch_line:
                break

            advanced = True
            if self.segment_index >= self.path.segment_count - 1:
                self.finished = True
            else:
                self.segment_index += 1

        return advanced


def _position_ne(values):
    """
    Validate and convert input to a 2-D ``[north, east]`` float vector.

    将输入校验并转换为二维 ``[北向, 东向]`` 浮点向量。
    """
    position = np.asarray(values, dtype=float)
    if position.shape != (2,):
        raise ValueError(
            'position_ne must have shape (2,), '
            f'got {position.shape}'
        )
    if not np.all(np.isfinite(position)):
        raise ValueError('position_ne must contain finite values')
    return position
