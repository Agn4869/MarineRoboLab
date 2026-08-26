# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Bridge the legacy six-vessel waypoint array to one ROS ENU Path."""

from dataclasses import dataclass
from functools import lru_cache
import math

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


@dataclass(frozen=True)
class LegacyWaypoint:
    """Store one legacy local-NED waypoint triple."""

    north_m: float
    east_m: float
    speed_value: float


def decode_legacy_waypoints(values, vessel_count=6):
    """Decode legacy [count, north, east, speed, ...] vessel blocks."""
    data = tuple(float(value) for value in values)
    if vessel_count <= 0:
        raise ValueError('vessel_count must be positive')
    if not all(math.isfinite(value) for value in data):
        raise ValueError('legacy waypoint payload must be finite')

    @lru_cache(maxsize=None)
    def parse(vessel_index, offset):
        if vessel_index == vessel_count:
            return () if offset == len(data) else None
        if offset >= len(data):
            return None

        count_value = data[offset]
        count = int(round(count_value))
        if count < 0 or abs(count_value - count) > 1e-9:
            return None

        block_start = offset + 1
        block_end = block_start + 3 * count
        if block_end <= len(data):
            waypoints = tuple(
                LegacyWaypoint(
                    north_m=data[block_start + 3 * index],
                    east_m=data[block_start + 3 * index + 1],
                    speed_value=data[block_start + 3 * index + 2],
                )
                for index in range(count)
            )
            remaining = parse(vessel_index + 1, block_end)
            if remaining is not None:
                return (waypoints,) + remaining

        # 旧 GUI 用 [1] 表示仍含一个空占位列表的无航点船舶。
        if count == 1:
            remaining = parse(vessel_index + 1, block_start)
            if remaining is not None:
                return ((),) + remaining
        return None

    decoded = parse(0, 0)
    if decoded is None:
        raise ValueError('legacy waypoint payload is malformed')
    return decoded


class LegacyWaypointBridge(Node):
    """Publish one selected legacy vessel route as nav_msgs/Path."""

    def __init__(self):
        """Create configurable legacy input and ROS Path output topics."""
        super().__init__('legacy_waypoint_bridge')
        self.declare_parameter(
            'input_topic',
            '/communication_up_waypoints',
        )
        self.declare_parameter(
            'output_topic',
            '/legacy_waypoint_path',
        )
        self.declare_parameter('vessel_index', 0)
        self.declare_parameter('frame_id', 'map')

        input_topic = self.get_parameter(
            'input_topic'
        ).get_parameter_value().string_value
        output_topic = self.get_parameter(
            'output_topic'
        ).get_parameter_value().string_value
        self.vessel_index = self.get_parameter(
            'vessel_index'
        ).get_parameter_value().integer_value
        self.frame_id = self.get_parameter(
            'frame_id'
        ).get_parameter_value().string_value

        self.publisher = self.create_publisher(Path, output_topic, 10)
        self.subscription = self.create_subscription(
            Float64MultiArray,
            input_topic,
            self._waypoint_callback,
            10,
        )

    def _waypoint_callback(self, message):
        try:
            vessel_paths = decode_legacy_waypoints(message.data)
            selected_path = vessel_paths[self.vessel_index]
        except (IndexError, ValueError) as error:
            self.get_logger().warning(str(error))
            return

        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = self.frame_id

        for waypoint in selected_path:
            pose = PoseStamped()
            pose.header = path.header
            # 旧数据是 NED [north, east]，ROS map 使用 ENU [east, north]。
            pose.pose.position.x = waypoint.east_m
            pose.pose.position.y = waypoint.north_m
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)

        self.publisher.publish(path)


def main(args=None):
    """Run the ROS 2 legacy waypoint bridge."""
    rclpy.init(args=args)
    node = LegacyWaypointBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
