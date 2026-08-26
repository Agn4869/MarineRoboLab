# Copyright 2026 WangHR
# Licensed under the MIT License.

"""ROS 2 telemetry bridge and local HTTP server for the operator UI."""

import json
import math
from pathlib import Path as FilePath
import queue
import re
import threading
import time
import webbrowser

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from marine_operator_ui.geo import enu_to_wgs84
from marine_operator_ui.geo import quaternion_to_heading_deg
from marine_operator_ui.geo import wgs84_to_enu
from marine_operator_ui.http_server import OperatorHttpServer
from marine_operator_ui.http_server import resolve_tile_path as _resolve_tile_path
from marine_operator_ui.http_server import start_operator_http_server
from marine_operator_ui.vessel_store import VesselStore
from marine_operator_ui.vessel_store import VesselTelemetry
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix


class OperatorUiNode(Node):
    """Expose multi-vessel ROS state and accept browser waypoint paths."""

    def __init__(self) -> None:
        super().__init__('marine_operator_ui')
        self.declare_parameter(
            'odometry_topic_template',
            '/vessels/{vessel_id}/odometry',
        )
        self.declare_parameter(
            'gps_topic_template',
            '/vessels/{vessel_id}/fix',
        )
        self.declare_parameter(
            'waypoint_topic_template',
            '/vessels/{vessel_id}/waypoint_path',
        )
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('origin_latitude_deg', 30.0)
        self.declare_parameter('origin_longitude_deg', 114.0)
        self.declare_parameter('prefer_gps_position', True)
        self.declare_parameter('max_track_points', 200)
        self.declare_parameter('vessel_timeout_s', 10.0)
        self.declare_parameter('discovery_period_s', 1.0)
        self.declare_parameter('http_bind_address', '127.0.0.1')
        self.declare_parameter('http_port', 8765)
        self.declare_parameter('open_browser', False)
        self.declare_parameter('background_geojson_path', '')
        self.declare_parameter('tile_root_path', '')
        self.declare_parameter('tile_min_zoom', 10)
        self.declare_parameter('tile_max_zoom', 19)

        self.origin_latitude_deg = self._double_parameter(
            'origin_latitude_deg'
        )
        self.origin_longitude_deg = self._double_parameter(
            'origin_longitude_deg'
        )
        enu_to_wgs84(
            0.0,
            0.0,
            self.origin_latitude_deg,
            self.origin_longitude_deg,
        )
        self.map_frame = self.get_parameter(
            'map_frame'
        ).get_parameter_value().string_value
        self.prefer_gps_position = self.get_parameter(
            'prefer_gps_position'
        ).get_parameter_value().bool_value
        self.vessel_timeout_s = self._double_parameter('vessel_timeout_s')
        discovery_period_s = self._double_parameter('discovery_period_s')
        if self.vessel_timeout_s <= 0.0:
            raise ValueError('vessel_timeout_s must be positive')
        if discovery_period_s <= 0.0:
            raise ValueError('discovery_period_s must be positive')
        max_track_points = self.get_parameter(
            'max_track_points'
        ).get_parameter_value().integer_value
        self.store = VesselStore(
            max_track_points=max_track_points,
            track_reset_gap_s=self.vessel_timeout_s,
        )
        self._latest_gps: dict[str, tuple[float, float]] = {}
        self._latest_motion: dict[str, tuple[float, float]] = {}
        self._waypoint_queue: queue.Queue = queue.Queue()
        self._last_published: dict[str, dict] = {}
        self._background_geojson = self._load_background_geojson()
        self.tile_min_zoom = self.get_parameter(
            'tile_min_zoom'
        ).get_parameter_value().integer_value
        self.tile_max_zoom = self.get_parameter(
            'tile_max_zoom'
        ).get_parameter_value().integer_value
        self._tile_root_path = self._load_tile_root()
        self._odometry_topic_template = self._string_parameter(
            'odometry_topic_template'
        )
        self._gps_topic_template = self._string_parameter(
            'gps_topic_template'
        )
        self._waypoint_topic_template = self._string_parameter(
            'waypoint_topic_template'
        )
        for template in (
            self._odometry_topic_template,
            self._gps_topic_template,
            self._waypoint_topic_template,
        ):
            _topic_pattern(template)
        self._vessel_lock = threading.RLock()
        self._odometry_subscriptions = {}
        self._gps_subscriptions = {}
        self._path_publishers = {}

        self._discover_vessels()
        self.create_timer(discovery_period_s, self._discover_vessels)
        self.create_timer(0.05, self._publish_queued_waypoints)
        self._http_server = self._start_http_server()
        self.http_port = int(self._http_server.server_address[1])
        address = self.get_parameter(
            'http_bind_address'
        ).get_parameter_value().string_value
        display_host = '127.0.0.1' if address in ('0.0.0.0', '::') else address
        self.dashboard_url = f'http://{display_host}:{self.http_port}'
        self.get_logger().info(
            f'operator map ready: {self.dashboard_url}'
        )
        if self.get_parameter(
            'open_browser'
        ).get_parameter_value().bool_value:
            threading.Thread(
                target=webbrowser.open,
                args=(self.dashboard_url,),
                daemon=True,
            ).start()

    def state_payload(self) -> dict:
        """Return the current JSON API payload."""
        vessels = [
            vessel for vessel in self.store.snapshot()
            if vessel['age_s'] <= self.vessel_timeout_s
        ]
        return {
            'origin': {
                'latitude_deg': self.origin_latitude_deg,
                'longitude_deg': self.origin_longitude_deg,
            },
            'vessel_ids': [vessel['vessel_id'] for vessel in vessels],
            'vessels': vessels,
            'last_published': dict(self._last_published),
            'background_available': self._background_geojson is not None,
            'tiles': {
                'available': self._tile_root_path is not None,
                'min_zoom': self.tile_min_zoom,
                'max_zoom': self.tile_max_zoom,
            },
        }

    def enqueue_waypoints(self, payload: dict) -> tuple[str, int]:
        """Validate one browser request and queue it for ROS publication."""
        if not isinstance(payload, dict):
            raise ValueError('request body must be a JSON object')
        vessel_id = str(payload.get('vessel_id', '')).strip()
        with self._vessel_lock:
            known_vessel = vessel_id in self._path_publishers
        if not known_vessel:
            raise ValueError(f'unknown vessel_id: {vessel_id}')
        raw_points = payload.get('points')
        if not isinstance(raw_points, list) or not raw_points:
            raise ValueError('points must be a non-empty list')
        if len(raw_points) > 100:
            raise ValueError('a path may contain at most 100 waypoints')
        points = []
        for raw_point in raw_points:
            if not isinstance(raw_point, dict):
                raise ValueError('each waypoint must be a JSON object')
            latitude_deg = float(raw_point['latitude_deg'])
            longitude_deg = float(raw_point['longitude_deg'])
            wgs84_to_enu(
                latitude_deg,
                longitude_deg,
                self.origin_latitude_deg,
                self.origin_longitude_deg,
            )
            points.append((latitude_deg, longitude_deg))
        self._waypoint_queue.put((vessel_id, tuple(points)))
        return vessel_id, len(points)

    def destroy_node(self) -> bool:
        """Stop the local HTTP service before destroying the ROS node."""
        server = getattr(self, '_http_server', None)
        if server is not None:
            server.shutdown()
            server.server_close()
            thread = getattr(server, 'serve_thread', None)
            if thread is not None:
                thread.join(timeout=2.0)
            self._http_server = None
        return super().destroy_node()

    def _on_odometry(self, vessel_id: str, message: Odometry) -> None:
        orientation = message.pose.pose.orientation
        try:
            heading_deg = quaternion_to_heading_deg(
                orientation.x,
                orientation.y,
                orientation.z,
                orientation.w,
            )
        except ValueError as error:
            self.get_logger().warning(str(error))
            return
        linear = message.twist.twist.linear
        speed_m_s = math.sqrt(
            linear.x * linear.x
            + linear.y * linear.y
            + linear.z * linear.z
        )
        self._latest_motion[vessel_id] = (heading_deg, speed_m_s)
        if self.prefer_gps_position and vessel_id in self._latest_gps:
            latitude_deg, longitude_deg = self._latest_gps[vessel_id]
        else:
            position = message.pose.pose.position
            latitude_deg, longitude_deg = enu_to_wgs84(
                position.x,
                position.y,
                self.origin_latitude_deg,
                self.origin_longitude_deg,
            )
        self._update_store(
            vessel_id,
            latitude_deg,
            longitude_deg,
            heading_deg,
            speed_m_s,
        )

    def _on_gps(self, vessel_id: str, message: NavSatFix) -> None:
        if message.status.status < 0:
            return
        try:
            wgs84_to_enu(
                message.latitude,
                message.longitude,
                self.origin_latitude_deg,
                self.origin_longitude_deg,
            )
        except ValueError:
            return
        self._latest_gps[vessel_id] = (
            message.latitude,
            message.longitude,
        )
        heading_deg, speed_m_s = self._latest_motion.get(
            vessel_id,
            (0.0, 0.0),
        )
        self._update_store(
            vessel_id,
            message.latitude,
            message.longitude,
            heading_deg,
            speed_m_s,
        )

    def _update_store(
        self,
        vessel_id: str,
        latitude_deg: float,
        longitude_deg: float,
        heading_deg: float,
        speed_m_s: float,
    ) -> None:
        self.store.update(VesselTelemetry(
            vessel_id=vessel_id,
            latitude_deg=latitude_deg,
            longitude_deg=longitude_deg,
            heading_deg=heading_deg,
            speed_m_s=speed_m_s,
            received_time_s=time.time(),
        ))

    def _discover_vessels(self) -> None:
        """Subscribe to vessel topics that currently have ROS publishers."""
        discovered_ids = set()
        for topic_name, topic_types in self.get_topic_names_and_types():
            if not self.get_publishers_info_by_topic(topic_name):
                continue
            if 'nav_msgs/msg/Odometry' in topic_types:
                vessel_id = _vessel_id_from_topic(
                    self._odometry_topic_template,
                    topic_name,
                )
                if vessel_id is not None:
                    discovered_ids.add(vessel_id)
            if 'sensor_msgs/msg/NavSatFix' in topic_types:
                vessel_id = _vessel_id_from_topic(
                    self._gps_topic_template,
                    topic_name,
                )
                if vessel_id is not None:
                    discovered_ids.add(vessel_id)
        for vessel_id in sorted(discovered_ids):
            self._register_vessel(vessel_id)

    def _register_vessel(self, vessel_id: str) -> None:
        with self._vessel_lock:
            if vessel_id in self._path_publishers:
                return
            self._odometry_subscriptions[vessel_id] = (
                self.create_subscription(
                    Odometry,
                    _topic(self._odometry_topic_template, vessel_id),
                    lambda message, selected_id=vessel_id: self._on_odometry(
                        selected_id,
                        message,
                    ),
                    10,
                )
            )
            self._gps_subscriptions[vessel_id] = self.create_subscription(
                NavSatFix,
                _topic(self._gps_topic_template, vessel_id),
                lambda message, selected_id=vessel_id: self._on_gps(
                    selected_id,
                    message,
                ),
                10,
            )
            self._path_publishers[vessel_id] = self.create_publisher(
                Path,
                _topic(self._waypoint_topic_template, vessel_id),
                10,
            )
        self.get_logger().info(f'discovered vessel: {vessel_id}')

    def _publish_queued_waypoints(self) -> None:
        while True:
            try:
                vessel_id, points = self._waypoint_queue.get_nowait()
            except queue.Empty:
                return
            with self._vessel_lock:
                publisher = self._path_publishers.get(vessel_id)
            if publisher is None:
                self.get_logger().warning(
                    f'ignored waypoints for unknown vessel: {vessel_id}'
                )
                continue
            message = Path()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = self.map_frame
            for latitude_deg, longitude_deg in points:
                east_m, north_m = wgs84_to_enu(
                    latitude_deg,
                    longitude_deg,
                    self.origin_latitude_deg,
                    self.origin_longitude_deg,
                )
                pose = PoseStamped()
                pose.header = message.header
                pose.pose.position.x = east_m
                pose.pose.position.y = north_m
                pose.pose.orientation.w = 1.0
                message.poses.append(pose)
            publisher.publish(message)
            self._last_published[vessel_id] = {
                'count': len(points),
                'published_time_s': time.time(),
            }
            self.get_logger().info(
                f'published {len(points)} waypoints for {vessel_id}'
            )

    def _start_http_server(self) -> OperatorHttpServer:
        address = self._string_parameter('http_bind_address')
        port = self.get_parameter(
            'http_port'
        ).get_parameter_value().integer_value
        share = FilePath(get_package_share_directory('marine_operator_ui'))
        return start_operator_http_server(
            operator_node=self,
            bind_address=address,
            port=port,
            web_root=share / 'web',
            background_geojson=self._background_geojson,
            tile_root_path=self._tile_root_path,
            tile_min_zoom=self.tile_min_zoom,
            tile_max_zoom=self.tile_max_zoom,
        )

    def _load_background_geojson(self) -> bytes | None:
        value = self.get_parameter(
            'background_geojson_path'
        ).get_parameter_value().string_value.strip()
        if not value:
            return None
        path = FilePath(value).expanduser().resolve()
        if not path.is_file():
            raise ValueError(f'background GeoJSON does not exist: {path}')
        if path.stat().st_size > 50 * 1024 * 1024:
            raise ValueError('background GeoJSON must not exceed 50 MiB')
        payload = path.read_bytes()
        try:
            document = json.loads(payload.decode('utf-8'))
        except (UnicodeDecodeError, json.JSONDecodeError) as error:
            raise ValueError('background GeoJSON is not valid UTF-8 JSON') from error
        if not isinstance(document, dict) or 'type' not in document:
            raise ValueError('background GeoJSON must contain a type field')
        self.get_logger().info(f'loaded local background: {path}')
        return payload

    def _load_tile_root(self) -> FilePath | None:
        if not 0 <= self.tile_min_zoom <= self.tile_max_zoom <= 30:
            raise ValueError(
                'tile zoom range must satisfy 0 <= min <= max <= 30'
            )
        value = self.get_parameter(
            'tile_root_path'
        ).get_parameter_value().string_value.strip()
        if not value:
            return None
        path = FilePath(value).expanduser().resolve()
        if not path.is_dir():
            raise ValueError(f'tile root does not exist: {path}')
        self.get_logger().info(f'using local map tiles: {path}')
        return path

    def _string_parameter(self, name: str) -> str:
        value = self.get_parameter(name).get_parameter_value().string_value
        if not value:
            raise ValueError(f'{name} must not be empty')
        return value

    def _double_parameter(self, name: str) -> float:
        value = self.get_parameter(name).get_parameter_value().double_value
        if not math.isfinite(value):
            raise ValueError(f'{name} must be finite')
        return value


def _topic(template: str, vessel_id: str) -> str:
    try:
        topic = template.format(vessel_id=vessel_id)
    except (KeyError, ValueError) as error:
        raise ValueError(f'invalid topic template: {template}') from error
    if not topic:
        raise ValueError('formatted topic must not be empty')
    return topic


def _topic_pattern(template: str) -> re.Pattern:
    if template.count('{vessel_id}') != 1:
        raise ValueError(
            'topic template must contain exactly one {vessel_id}'
        )
    prefix, suffix = template.split('{vessel_id}')
    return re.compile(
        rf'^{re.escape(prefix)}(?P<vessel_id>[^/]+){re.escape(suffix)}$'
    )


def _vessel_id_from_topic(template: str, topic_name: str) -> str | None:
    """Extract one vessel ID from a topic matching the configured template."""
    match = _topic_pattern(template).fullmatch(topic_name)
    if match is None:
        return None
    vessel_id = match.group('vessel_id').strip()
    return vessel_id or None


def main(args=None) -> None:
    """Run the ROS 2 operator-map server."""
    rclpy.init(args=args)
    node = OperatorUiNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
