# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Convert pure perception observations into marine ROS messages."""

from marine_interfaces.msg import TrackedObstacle
from marine_interfaces.msg import TrackedObstacleArray

from marine_perception.observation import ObstacleObservation


def to_tracked_obstacle(observation: ObstacleObservation) -> TrackedObstacle:
    """Serialize one validated observation."""
    message = TrackedObstacle()
    message.track_id = observation.track_id
    message.class_name = observation.class_name
    message.classification_confidence = observation.classification_confidence
    message.existence_probability = observation.existence_probability
    message.pose.pose.position.x = observation.position_m[0]
    message.pose.pose.position.y = observation.position_m[1]
    message.pose.pose.position.z = observation.position_m[2]
    message.pose.pose.orientation.w = 1.0
    message.velocity.twist.linear.x = observation.velocity_m_s[0]
    message.velocity.twist.linear.y = observation.velocity_m_s[1]
    message.velocity.twist.linear.z = observation.velocity_m_s[2]
    message.size.x = observation.size_m[0]
    message.size.y = observation.size_m[1]
    message.size.z = observation.size_m[2]
    message.range_m = observation.range_m
    message.bearing_rad = observation.bearing_rad
    message.source_mask = int(observation.source_mask)
    message.medium = int(observation.medium)
    return message


def to_tracked_obstacle_array(
    observations,
    *,
    stamp,
    frame_id: str,
) -> TrackedObstacleArray:
    """Serialize observations with one shared timestamp and frame."""
    message = TrackedObstacleArray()
    message.header.stamp = stamp
    message.header.frame_id = str(frame_id)
    message.obstacles = [
        to_tracked_obstacle(observation)
        for observation in observations
    ]
    return message
