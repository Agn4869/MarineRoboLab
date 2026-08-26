# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Publish three small moving-vessel trajectories for UI smoke testing."""

import math
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class DemoVesselsNode(Node):
    """Generate deterministic local-ENU odometry for three demo vessels."""

    def __init__(self) -> None:
        super().__init__('marine_operator_ui_demo')
        self.declare_parameter(
            'vessel_ids',
            ['vessel_1', 'vessel_2', 'vessel_3'],
        )
        self.declare_parameter(
            'odometry_topic_template',
            '/vessels/{vessel_id}/odometry',
        )
        vessel_ids = self.get_parameter(
            'vessel_ids'
        ).get_parameter_value().string_array_value
        template = self.get_parameter(
            'odometry_topic_template'
        ).get_parameter_value().string_value
        self.publishers_by_id = {
            vessel_id: self.create_publisher(
                Odometry,
                template.format(vessel_id=vessel_id),
                10,
            )
            for vessel_id in vessel_ids
        }
        self.start_time = time.monotonic()
        self.create_timer(0.1, self._publish)

    def _publish(self) -> None:
        elapsed_s = time.monotonic() - self.start_time
        stamp = self.get_clock().now().to_msg()
        for index, (vessel_id, publisher) in enumerate(
            self.publishers_by_id.items()
        ):
            radius_m = 25.0 + 8.0 * index
            angular_rate = 0.035 + 0.005 * index
            angle_rad = angular_rate * elapsed_s + 1.6 * index
            east_m = radius_m * math.cos(angle_rad)
            north_m = radius_m * math.sin(angle_rad)
            east_velocity = -radius_m * angular_rate * math.sin(angle_rad)
            north_velocity = radius_m * angular_rate * math.cos(angle_rad)
            yaw_rad = math.atan2(north_velocity, east_velocity)

            message = Odometry()
            message.header.stamp = stamp
            message.header.frame_id = 'map'
            message.child_frame_id = f'{vessel_id}/base_link'
            message.pose.pose.position.x = east_m
            message.pose.pose.position.y = north_m
            message.pose.pose.orientation.z = math.sin(yaw_rad * 0.5)
            message.pose.pose.orientation.w = math.cos(yaw_rad * 0.5)
            message.twist.twist.linear.x = east_velocity
            message.twist.twist.linear.y = north_velocity
            publisher.publish(message)


def main(args=None) -> None:
    """Run the three-vessel demo publisher."""
    rclpy.init(args=args)
    node = DemoVesselsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
