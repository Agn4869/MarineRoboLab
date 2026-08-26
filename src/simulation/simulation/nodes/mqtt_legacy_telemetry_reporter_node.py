# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Publish ROS vessel odometry as legacy MQTT 0411 telemetry."""

import math

from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from simulation.communication.mqtt_legacy_protocol import Telemetry0411
from simulation.core.geodesy import GeodeticOrigin
from simulation.core.geodesy import ned_to_geodetic


class MQTTLegacyTelemetryReporterNode(Node):
    """Convert one vessel's ROS odometry to MQTT topic 0411."""

    def __init__(self):
        """Create the ROS subscription and MQTT publisher."""
        super().__init__('mqtt_legacy_telemetry_reporter')
        self.declare_parameter('broker_host', '127.0.0.1')
        self.declare_parameter('broker_port', 1883)
        self.declare_parameter('client_id', '')
        self.declare_parameter('vessel_id', 'vessel_1')
        self.declare_parameter('state_topic', '0411')
        self.declare_parameter('qos', 0)
        self.declare_parameter('keepalive_s', 30)
        self.declare_parameter('username', '')
        self.declare_parameter('password', '')
        self.declare_parameter('origin_latitude_deg', 22.3601885)
        self.declare_parameter('origin_longitude_deg', 113.5894056)
        self.declare_parameter('origin_altitude_m', 0.0)
        self.declare_parameter(
            'odometry_topic_template',
            '/vessels/{vessel_id}/odometry',
        )

        self.broker_host = self._required_string('broker_host')
        self.broker_port = self._integer('broker_port')
        self.vessel_id = self._required_string('vessel_id')
        self.state_topic = self._required_string('state_topic')
        self.qos = self._integer('qos')
        self.keepalive_s = self._integer('keepalive_s')
        if not 1 <= self.broker_port <= 65535:
            raise ValueError('broker_port must be within [1, 65535]')
        if self.qos not in (0, 1, 2):
            raise ValueError('qos must be 0, 1, or 2')
        if self.keepalive_s <= 0:
            raise ValueError('keepalive_s must be positive')
        self.origin = GeodeticOrigin(
            self._double('origin_latitude_deg'),
            self._double('origin_longitude_deg'),
            self._double('origin_altitude_m'),
        )
        topic_template = self._required_string(
            'odometry_topic_template'
        )
        if topic_template.count('{vessel_id}') != 1:
            raise ValueError(
                'odometry_topic_template must contain one {vessel_id}'
            )
        odometry_topic = topic_template.format(vessel_id=self.vessel_id)
        self._connected = False
        self._mqtt_client = self._start_mqtt()
        self.odometry_subscription = self.create_subscription(
            Odometry,
            odometry_topic,
            self._on_odometry,
            10,
        )
        self.get_logger().info(
            f'{odometry_topic} -> '
            f'mqtt://{self.broker_host}:{self.broker_port}/'
            f'{self.state_topic}'
        )

    def destroy_node(self):
        """Stop MQTT before destroying ROS resources."""
        client = getattr(self, '_mqtt_client', None)
        if client is not None:
            client.loop_stop()
            client.disconnect()
            self._mqtt_client = None
        return super().destroy_node()

    def _start_mqtt(self):
        try:
            import paho.mqtt.client as mqtt
        except ModuleNotFoundError as error:
            raise RuntimeError(
                'paho-mqtt is required; install python3-paho-mqtt'
            ) from error
        client_id = str(self.get_parameter('client_id').value).strip()
        if not client_id:
            client_id = f'marine-ros2-0411-{self.vessel_id}'
        callback_api = getattr(mqtt, 'CallbackAPIVersion', None)
        if callback_api is None:
            client = mqtt.Client(client_id=client_id)
        else:
            client = mqtt.Client(
                callback_api.VERSION1,
                client_id=client_id,
            )
        username = str(self.get_parameter('username').value)
        password = str(self.get_parameter('password').value)
        if username:
            client.username_pw_set(username, password or None)
        client.on_connect = self._on_mqtt_connect
        client.on_disconnect = self._on_mqtt_disconnect
        client.reconnect_delay_set(min_delay=1, max_delay=10)
        client.connect_async(
            self.broker_host,
            self.broker_port,
            self.keepalive_s,
        )
        client.loop_start()
        return client

    def _on_mqtt_connect(self, client, userdata, flags, reason_code):
        self._connected = int(reason_code) == 0
        if self._connected:
            self.get_logger().info('MQTT connected; 0411 reporting ready')
        else:
            self.get_logger().error(
                f'MQTT connection rejected: {reason_code}'
            )

    def _on_mqtt_disconnect(self, client, userdata, reason_code):
        self._connected = False
        if int(reason_code) != 0:
            self.get_logger().warning(
                f'MQTT disconnected unexpectedly: {reason_code}'
            )

    def _on_odometry(self, message):
        if not self._connected:
            return
        try:
            telemetry = telemetry_from_odometry(message, self.origin)
        except ValueError as error:
            self.get_logger().warning(f'ignored invalid odometry: {error}')
            return
        self._mqtt_client.publish(
            self.state_topic,
            telemetry.to_json(),
            qos=self.qos,
            retain=False,
        )

    def _required_string(self, name):
        value = str(self.get_parameter(name).value).strip()
        if not value:
            raise ValueError(f'{name} must not be empty')
        return value

    def _integer(self, name):
        return int(self.get_parameter(name).value)

    def _double(self, name):
        return float(self.get_parameter(name).value)


def telemetry_from_odometry(message, origin):
    """Convert ROS ENU/FLU odometry to one legacy 0411 sample."""
    if not isinstance(message, Odometry):
        raise TypeError('message must be nav_msgs/Odometry')
    if not isinstance(origin, GeodeticOrigin):
        raise TypeError('origin must be a GeodeticOrigin')
    position = message.pose.pose.position
    latitude, longitude, altitude = ned_to_geodetic(
        np.array([position.y, position.x, -position.z], dtype=float),
        origin,
    )
    roll, pitch, yaw = _rpy_from_quaternion(
        message.pose.pose.orientation.x,
        message.pose.pose.orientation.y,
        message.pose.pose.orientation.z,
        message.pose.pose.orientation.w,
    )
    heading = _clean_angle(90.0 - math.degrees(yaw))
    linear = message.twist.twist.linear
    east_speed = _clean_zero(
        math.cos(yaw) * linear.x - math.sin(yaw) * linear.y
    )
    north_speed = _clean_zero(
        math.sin(yaw) * linear.x + math.cos(yaw) * linear.y
    )
    vertical_speed = _clean_zero(float(linear.z))
    speed = math.hypot(east_speed, north_speed)
    if speed > 1e-9:
        course = _clean_angle(math.degrees(
            math.atan2(east_speed, north_speed)
        ))
    else:
        course = heading
    angular = message.twist.twist.angular
    return Telemetry0411(
        longitude=float(longitude),
        latitude=float(latitude),
        height=float(altitude),
        speed=float(speed),
        course=float(course),
        heading=float(heading),
        headingAcc=0.0,
        eastSpeed=float(east_speed),
        northSpeed=float(north_speed),
        verticalSpeed=vertical_speed,
        pitch=math.degrees(pitch),
        rolling=math.degrees(roll),
        angularX=float(angular.x),
        angularY=float(angular.y),
        angularZ=float(angular.z),
        accX=0.0,
        accY=0.0,
        accZ=0.0,
        deviceState=1.0,
    )


def _rpy_from_quaternion(x, y, z, w):
    values = tuple(float(value) for value in (x, y, z, w))
    if not all(math.isfinite(value) for value in values):
        raise ValueError('quaternion values must be finite')
    norm = math.sqrt(sum(value * value for value in values))
    if norm <= 1e-12:
        raise ValueError('quaternion norm must be positive')
    x, y, z, w = (value / norm for value in values)
    roll = math.atan2(
        2.0 * (w * x + y * z),
        1.0 - 2.0 * (x * x + y * y),
    )
    pitch_sine = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, pitch_sine)))
    yaw = math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z),
    )
    return roll, pitch, yaw


def _clean_angle(angle_deg):
    normalized = float(angle_deg) % 360.0
    if normalized < 1e-10 or 360.0 - normalized < 1e-10:
        return 0.0
    return normalized


def _clean_zero(value):
    number = float(value)
    return 0.0 if abs(number) < 1e-12 else number


def main(args=None):
    """Run the legacy MQTT telemetry reporter."""
    rclpy.init(args=args)
    node = MQTTLegacyTelemetryReporterNode()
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
