# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Fuse one camera detector and one LiDAR into tracked obstacles."""

from collections import deque
import math

from marine_interfaces.msg import TrackedObstacleArray
from marine_perception.fusion import fuse_image_lidar
from marine_perception.fusion import ImageDetection
from marine_perception.fusion import PointFilter
from marine_perception.projection import CameraIntrinsics
from marine_perception.projection import project_points
from marine_perception.projection import WideAngleModel
from marine_perception.ros_messages import to_tracked_obstacle_array
from marine_perception.tracking import NearestNeighborTracker
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener
from vision_msgs.msg import Detection2DArray


class LidarCameraFusionNode(Node):
    """Associate projected LiDAR points with image detections."""

    def __init__(self) -> None:
        super().__init__('lidar_camera_fusion')
        self._declare_parameters()
        self.camera_info_topic = self._string('camera_info_topic')
        self.detections_topic = self._string('detections_topic')
        self.pointcloud_topic = self._string('pointcloud_topic')
        output_topic = self._string('output_topic')
        self.base_frame = self._string('base_frame')
        self.camera_frame_override = self._string('camera_frame')
        self.cloud_frame_override = self._string('pointcloud_frame')
        self.maximum_sync_delta = self._float('maximum_sync_delta')
        self.projection_model = self._string('projection_model')
        self.intrinsics_reference_width = self._float(
            'pinhole_reference_width'
        )
        self.intrinsics_reference_height = self._float(
            'pinhole_reference_height'
        )
        self.wide_angle = WideAngleModel(
            horizontal_fov=self._float('wide_angle_horizontal_fov'),
            c1=self._float('wide_angle_c1'),
            c2=self._float('wide_angle_c2'),
            c3=self._float('wide_angle_c3'),
            focal_scale=self._float('wide_angle_f'),
            function=self._string('wide_angle_function'),
            scale_to_hfov=self._bool('wide_angle_scale_to_hfov'),
        )
        self.box_shrink_ratio = self._float('box_shrink_ratio')
        self.minimum_points = self._integer('minimum_points')
        self.buoy_minimum_points = self._integer(
            'buoy_minimum_points'
        )
        self.cluster_tolerance = self._float('cluster_tolerance')
        self.minimum_cluster_points = self._integer(
            'minimum_cluster_points'
        )
        self.point_filter = self._make_point_filter()
        self.tracker = NearestNeighborTracker(
            match_distance=self._float('tracking_match_distance'),
            hold_time=self._float('tracking_hold_time'),
            position_alpha=self._float('tracking_position_alpha'),
            velocity_alpha=self._float('tracking_velocity_alpha'),
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.latest_camera_info = None
        self.detection_cache = deque(maxlen=20)
        self.publisher = self.create_publisher(
            TrackedObstacleArray,
            output_topic,
            10,
        )
        self.create_subscription(
            CameraInfo,
            self.camera_info_topic,
            self._camera_info_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Detection2DArray,
            self.detections_topic,
            self._detections_callback,
            10,
        )
        self.create_subscription(
            PointCloud2,
            self.pointcloud_topic,
            self._pointcloud_callback,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            f'camera={self.camera_info_topic}, '
            f'lidar={self.pointcloud_topic}, output={output_topic}'
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter('camera_info_topic', 'camera/camera_info')
        self.declare_parameter('detections_topic', 'detections')
        self.declare_parameter('pointcloud_topic', 'lidar/points')
        self.declare_parameter('output_topic', 'tracked_obstacles')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('camera_frame', '')
        self.declare_parameter('pointcloud_frame', '')
        self.declare_parameter('maximum_sync_delta', 0.25)
        self.declare_parameter('projection_model', 'pinhole')
        self.declare_parameter('pinhole_reference_width', 0.0)
        self.declare_parameter('pinhole_reference_height', 0.0)
        self.declare_parameter('wide_angle_horizontal_fov', 3.054)
        self.declare_parameter('wide_angle_c1', 1.05)
        self.declare_parameter('wide_angle_c2', 4.0)
        self.declare_parameter('wide_angle_c3', 0.0)
        self.declare_parameter('wide_angle_f', 1.0)
        self.declare_parameter('wide_angle_function', 'tan')
        self.declare_parameter('wide_angle_scale_to_hfov', True)
        self.declare_parameter('box_shrink_ratio', 0.65)
        self.declare_parameter('minimum_points', 3)
        self.declare_parameter('buoy_minimum_points', 1)
        self.declare_parameter('cluster_tolerance', 0.65)
        self.declare_parameter('minimum_cluster_points', 3)
        self.declare_parameter('minimum_obstacle_z', -1.0)
        self.declare_parameter('maximum_obstacle_z', 8.0)
        self.declare_parameter('minimum_range', 0.5)
        self.declare_parameter('maximum_range', 120.0)
        self.declare_parameter('filter_self_points', False)
        self.declare_parameter('self_filter_x_min', -7.5)
        self.declare_parameter('self_filter_x_max', 7.3)
        self.declare_parameter('self_filter_y_abs', 2.8)
        self.declare_parameter('self_filter_z_min', -1.0)
        self.declare_parameter('self_filter_z_max', 3.5)
        self.declare_parameter('center_offset_buoy', 0.3)
        self.declare_parameter('center_offset_boat', 0.8)
        self.declare_parameter('center_offset_pillar', 0.2)
        self.declare_parameter('center_offset_block', 0.3)
        self.declare_parameter('tracking_match_distance', 2.0)
        self.declare_parameter('tracking_hold_time', 1.5)
        self.declare_parameter('tracking_position_alpha', 0.6)
        self.declare_parameter('tracking_velocity_alpha', 0.5)

    def _make_point_filter(self) -> PointFilter:
        self_bounds = None
        if self._bool('filter_self_points'):
            y_abs = self._float('self_filter_y_abs')
            self_bounds = (
                self._float('self_filter_x_min'),
                self._float('self_filter_x_max'),
                -y_abs,
                y_abs,
                self._float('self_filter_z_min'),
                self._float('self_filter_z_max'),
            )
        return PointFilter(
            minimum_z=self._float('minimum_obstacle_z'),
            maximum_z=self._float('maximum_obstacle_z'),
            minimum_range=self._float('minimum_range'),
            maximum_range=self._float('maximum_range'),
            self_bounds=self_bounds,
        )

    def _string(self, name: str) -> str:
        return str(self.get_parameter(name).value)

    def _float(self, name: str) -> float:
        return float(self.get_parameter(name).value)

    def _integer(self, name: str) -> int:
        return int(self.get_parameter(name).value)

    def _bool(self, name: str) -> bool:
        return bool(self.get_parameter(name).value)

    def _camera_info_callback(self, message: CameraInfo) -> None:
        self.latest_camera_info = message

    def _detections_callback(self, message: Detection2DArray) -> None:
        self.detection_cache.append(message)

    @staticmethod
    def _stamp_seconds(stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def _closest_detections(self, cloud_stamp):
        if not self.detection_cache:
            return None
        cloud_time = self._stamp_seconds(cloud_stamp)
        deltas = [
            abs(self._stamp_seconds(message.header.stamp) - cloud_time)
            for message in self.detection_cache
        ]
        index = int(np.argmin(deltas))
        if deltas[index] > self.maximum_sync_delta:
            return None
        message = self.detection_cache[index]
        del self.detection_cache[index]
        return message

    def _pointcloud_callback(self, cloud_message: PointCloud2) -> None:
        detections_message = self._closest_detections(
            cloud_message.header.stamp
        )
        if detections_message is None or self.latest_camera_info is None:
            return
        try:
            cloud_points = self._read_xyz(cloud_message)
            if cloud_points.size == 0:
                return
            cloud_frame = (
                self.cloud_frame_override
                or cloud_message.header.frame_id
            )
            camera_frame = (
                self.camera_frame_override
                or self.latest_camera_info.header.frame_id
            )
            stamp = Time.from_msg(cloud_message.header.stamp)
            camera_from_cloud = self._lookup_matrix(
                camera_frame,
                cloud_frame,
                stamp,
            )
            base_from_cloud = self._lookup_matrix(
                self.base_frame,
                cloud_frame,
                stamp,
            )
            camera_points = self._apply_transform(
                cloud_points,
                camera_from_cloud,
            )
            base_points = self._apply_transform(
                cloud_points,
                base_from_cloud,
            )
            mask = self.point_filter.mask(base_points)
            camera_points = camera_points[mask]
            base_points = base_points[mask]
            intrinsics = CameraIntrinsics(
                width=int(self.latest_camera_info.width),
                height=int(self.latest_camera_info.height),
                matrix=tuple(self.latest_camera_info.k),
                reference_width=self.intrinsics_reference_width,
                reference_height=self.intrinsics_reference_height,
            )
            pixel_u, pixel_v, valid = project_points(
                camera_points,
                intrinsics,
                self.projection_model,
                self.wide_angle,
            )
            fused = fuse_image_lidar(
                self._image_detections(detections_message),
                camera_points,
                base_points,
                pixel_u,
                pixel_v,
                valid,
                base_from_cloud[:3, 3],
                box_shrink_ratio=self.box_shrink_ratio,
                minimum_points=self.minimum_points,
                cluster_tolerance=self.cluster_tolerance,
                minimum_cluster_points=self.minimum_cluster_points,
                class_minimum_points={
                    'buoy': self.buoy_minimum_points,
                },
                class_center_offsets={
                    'buoy': self._float('center_offset_buoy'),
                    'boat': self._float('center_offset_boat'),
                    'pillar': self._float('center_offset_pillar'),
                    'block': self._float('center_offset_block'),
                },
            )
            observations = self.tracker.update(
                fused,
                self._stamp_seconds(cloud_message.header.stamp),
            )
            self.publisher.publish(to_tracked_obstacle_array(
                observations,
                stamp=cloud_message.header.stamp,
                frame_id=self.base_frame,
            ))
        except (TransformException, ValueError) as error:
            self.get_logger().warning(f'Fusion skipped: {error}')
        except Exception as error:
            self.get_logger().error(f'Fusion failed: {error}')

    def _lookup_matrix(
        self,
        target_frame: str,
        source_frame: str,
        stamp: Time,
    ) -> np.ndarray:
        transform = self.tf_buffer.lookup_transform(
            target_frame,
            source_frame,
            stamp,
            timeout=Duration(seconds=0.1),
        ).transform
        rotation = self._quaternion_matrix(
            transform.rotation.x,
            transform.rotation.y,
            transform.rotation.z,
            transform.rotation.w,
        )
        matrix = np.eye(4, dtype=np.float64)
        matrix[:3, :3] = rotation
        matrix[:3, 3] = [
            transform.translation.x,
            transform.translation.y,
            transform.translation.z,
        ]
        return matrix

    @staticmethod
    def _quaternion_matrix(x_value, y_value, z_value, w_value):
        norm = math.sqrt(
            x_value ** 2 + y_value ** 2 + z_value ** 2 + w_value ** 2
        )
        if norm <= 1e-12:
            raise ValueError('TF quaternion has zero norm')
        x_value /= norm
        y_value /= norm
        z_value /= norm
        w_value /= norm
        return np.array([
            [
                1.0 - 2.0 * (y_value ** 2 + z_value ** 2),
                2.0 * (x_value * y_value - z_value * w_value),
                2.0 * (x_value * z_value + y_value * w_value),
            ],
            [
                2.0 * (x_value * y_value + z_value * w_value),
                1.0 - 2.0 * (x_value ** 2 + z_value ** 2),
                2.0 * (y_value * z_value - x_value * w_value),
            ],
            [
                2.0 * (x_value * z_value - y_value * w_value),
                2.0 * (y_value * z_value + x_value * w_value),
                1.0 - 2.0 * (x_value ** 2 + y_value ** 2),
            ],
        ])

    @staticmethod
    def _apply_transform(points: np.ndarray, transform: np.ndarray):
        return points @ transform[:3, :3].T + transform[:3, 3]

    @staticmethod
    def _read_xyz(message: PointCloud2) -> np.ndarray:
        values = point_cloud2.read_points(
            message,
            field_names=('x', 'y', 'z'),
            skip_nans=True,
        )
        array = np.asarray(values)
        if array.dtype.names:
            return np.column_stack([
                array['x'],
                array['y'],
                array['z'],
            ]).astype(np.float64, copy=False)
        return np.asarray(list(values), dtype=np.float64).reshape((-1, 3))

    @staticmethod
    def _image_detections(message: Detection2DArray):
        detections = []
        for detection in message.detections:
            if not detection.results:
                continue
            hypothesis = max(
                detection.results,
                key=lambda result: result.hypothesis.score,
            ).hypothesis
            detections.append(ImageDetection(
                class_name=hypothesis.class_id,
                confidence=hypothesis.score,
                center_x=detection.bbox.center.position.x,
                center_y=detection.bbox.center.position.y,
                width=detection.bbox.size_x,
                height=detection.bbox.size_y,
            ))
        return detections


def main(args=None) -> None:
    """Run the LiDAR-camera fusion node."""
    rclpy.init(args=args)
    node = LidarCameraFusionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
