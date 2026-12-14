# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Bridge legacy MQTT topics 0411 and 0361 to standard ROS 2 topics."""

import math
import queue

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from simulation.communication.mqtt_legacy_protocol import Control0361
from simulation.communication.mqtt_legacy_protocol import parse_0361
from simulation.communication.mqtt_legacy_protocol import parse_0411
from simulation.core.geodesy import geodetic_to_ned, GeodeticOrigin
from std_msgs.msg import String


class MQTTLegacyBridgeNode(Node):
    """Receive 0411 telemetry and optionally transmit validated 0361 JSON."""

    def __init__(self):
        super().__init__('mqtt_legacy_bridge')
        self.declare_parameter('broker_host', '127.0.0.1')
        self.declare_parameter('broker_port', 1883)
        self.declare_parameter('client_id', 'marine-ros2-legacy-bridge')
        self.declare_parameter('vessel_id', 'vessel_1')
        self.declare_parameter('state_topic', '0411')
        self.declare_parameter('control_topic', '0361')
        self.declare_parameter('enable_control_publish', False)
        self.declare_parameter('qos', 0)
        self.declare_parameter('keepalive_s', 30)
        self.declare_parameter('username', '')
        self.declare_parameter('password', '')
        self.declare_parameter('origin_latitude_deg', 22.3601885)
        self.declare_parameter('origin_longitude_deg', 113.5894056)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('speed_scale_to_m_s', 1.0)
        self.declare_parameter(
            'odometry_topic_template',
            '/vessels/{vessel_id}/odometry',
        )
        self.declare_parameter(
            'gps_topic_template',
            '/vessels/{vessel_id}/fix',
        )
        self.declare_parameter(
            'imu_topic_template',
            '/vessels/{vessel_id}/imu',
        )
        self.declare_parameter(
            'ros_control_json_topic_template',
            '/vessels/{vessel_id}/control_0361_json',
        )

        self.broker_host = self._required_string('broker_host')
        self.broker_port = self._integer('broker_port')
        self.client_id = self._required_string('client_id')
        self.vessel_id = self._required_string('vessel_id')
        self.state_topic = self._required_string('state_topic')
        self.control_topic = self._required_string('control_topic')
        self.enable_control_publish = bool(
            self.get_parameter('enable_control_publish').value
        )
        self.qos = self._integer('qos')
        self.keepalive_s = self._integer('keepalive_s')
        self.map_frame = self._required_string('map_frame')
        self.speed_scale = self._double('speed_scale_to_m_s')
        if not 1 <= self.broker_port <= 65535:
            raise ValueError('broker_port must be within [1, 65535]')
        if self.qos not in (0, 1, 2):
            raise ValueError('qos must be 0, 1, or 2')
        if self.keepalive_s <= 0:
            raise ValueError('keepalive_s must be positive')
        if not math.isfinite(self.speed_scale) or self.speed_scale <= 0.0:
            raise ValueError('speed_scale_to_m_s must be positive')

        self.origin = GeodeticOrigin(
            self._double('origin_latitude_deg'),
            self._double('origin_longitude_deg'),
        )
        self._telemetry_queue = queue.Queue(maxsize=1000)
        self._connected = False

        self.odometry_publisher = self.create_publisher(
            Odometry,
            self._formatted_topic('odometry_topic_template'),
            10,
        )
        self.gps_publisher = self.create_publisher(
            NavSatFix,
            self._formatted_topic('gps_topic_template'),
            10,
        )
        self.imu_publisher = self.create_publisher(
            Imu,
            self._formatted_topic('imu_topic_template'),
            10,
        )
        self.control_subscription = self.create_subscription(
            String,
            self._formatted_topic('ros_control_json_topic_template'),
            self._on_ros_control,
            10,
        )
        self.create_timer(0.02, self._drain_telemetry)
        self._mqtt_client = self._start_mqtt()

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
        callback_api = getattr(mqtt, 'CallbackAPIVersion', None)
        if callback_api is None:
            client = mqtt.Client(client_id=self.client_id)
        else:
            client = mqtt.Client(
                callback_api.VERSION1,
                client_id=self.client_id,
            )
        username = str(self.get_parameter('username').value)
        password = str(self.get_parameter('password').value)
        if username:
            client.username_pw_set(username, password or None)
        client.on_connect = self._on_mqtt_connect
        client.on_disconnect = self._on_mqtt_disconnect
        client.on_message = self._on_mqtt_message
        client.reconnect_delay_set(min_delay=1, max_delay=10)
        client.connect_async(
            self.broker_host,
            self.broker_port,
            self.keepalive_s,
        )
        client.loop_start()
        self.get_logger().info(
            f'connecting to mqtt://{self.broker_host}:{self.broker_port}; '
            f'0411={self.state_topic}, 0361={self.control_topic}'
        )
        return client

    def _on_mqtt_connect(self, client, userdata, flags, reason_code):
        self._connected = int(reason_code) == 0
        if not self._connected:
            self.get_logger().error(
                f'MQTT connection rejected: {reason_code}'
            )
            return
        client.subscribe(self.state_topic, qos=self.qos)
        self.get_logger().info(
            f'MQTT connected; subscribed to {self.state_topic}'
        )

    def _on_mqtt_disconnect(self, client, userdata, reason_code):
        self._connected = False
        if int(reason_code) != 0:
            self.get_logger().warning(
                f'MQTT disconnected unexpectedly: {reason_code}'
            )

    def _on_mqtt_message(self, client, userdata, message):
        if message.topic != self.state_topic:
            return
        if len(message.payload) > 16384:
            self.get_logger().warning('ignored oversized 0411 payload')
            return
        try:
            telemetry = parse_0411(message.payload)
        except ValueError as error:
            self.get_logger().warning(f'ignored invalid 0411: {error}')
            return
        try:
            self._telemetry_queue.put_nowait(telemetry)
        except queue.Full:
            self.get_logger().warning('0411 queue full; telemetry dropped')

    def _on_ros_control(self, message):
        if not self.enable_control_publish:
            self.get_logger().warning(
                'ignored 0361 ROS command: enable_control_publish is false'
            )
            return
        try:
            command = parse_0361(message.data)
        except ValueError as error:
            self.get_logger().warning(f'ignored invalid 0361: {error}')
            return
        if not self._connected:
            self.get_logger().warning('ignored 0361: MQTT is not connected')
            return
        self._mqtt_client.publish(
            self.control_topic,
            command.to_json(),
            qos=self.qos,
            retain=False,
        )

    def _drain_telemetry(self):
        while True:
            try:
                telemetry = self._telemetry_queue.get_nowait()
            except queue.Empty:
                return
            self._publish_telemetry(telemetry)

    def _publish_telemetry(self, telemetry):
        stamp = self.get_clock().now().to_msg()
        north_m, east_m, down_m = geodetic_to_ned(
            telemetry.latitude,
            telemetry.longitude,
            telemetry.height,
            self.origin,
        )
        roll_rad = math.radians(telemetry.rolling)
        pitch_rad = math.radians(telemetry.pitch)
        yaw_rad = math.radians(90.0 - telemetry.heading)
        qx, qy, qz, qw = _quaternion_from_rpy(
            roll_rad,
            pitch_rad,
            yaw_rad,
        )

        odometry = Odometry()
        odometry.header.stamp = stamp
        odometry.header.frame_id = self.map_frame
        odometry.child_frame_id = f'{self.vessel_id}/base_link'
        odometry.pose.pose.position.x = float(east_m)
        odometry.pose.pose.position.y = float(north_m)
        odometry.pose.pose.position.z = float(-down_m)
        odometry.pose.pose.orientation.x = qx
        odometry.pose.pose.orientation.y = qy
        odometry.pose.pose.orientation.z = qz
        odometry.pose.pose.orientation.w = qw
        odometry.twist.twist.linear.x = (
            telemetry.eastSpeed * self.speed_scale
        )
        odometry.twist.twist.linear.y = (
            telemetry.northSpeed * self.speed_scale
        )
        odometry.twist.twist.linear.z = (
            telemetry.verticalSpeed * self.speed_scale
        )
        if (
            abs(odometry.twist.twist.linear.x) < 1e-12
            and abs(odometry.twist.twist.linear.y) < 1e-12
            and telemetry.speed > 0.0
        ):
            odometry.twist.twist.linear.x = (
                telemetry.speed * self.speed_scale
            )
        odometry.twist.twist.angular.x = telemetry.angularX
        odometry.twist.twist.angular.y = telemetry.angularY
        odometry.twist.twist.angular.z = telemetry.angularZ
        self.odometry_publisher.publish(odometry)

        fix = NavSatFix()
        fix.header.stamp = stamp
        fix.header.frame_id = f'{self.vessel_id}/gps'
        fix.status.status = NavSatStatus.STATUS_FIX
        fix.status.service = NavSatStatus.SERVICE_GPS
        fix.latitude = telemetry.latitude
        fix.longitude = telemetry.longitude
        fix.altitude = telemetry.height
        self.gps_publisher.publish(fix)

        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = f'{self.vessel_id}/imu_link'
        imu.orientation = odometry.pose.pose.orientation
        imu.angular_velocity.x = telemetry.angularX
        imu.angular_velocity.y = telemetry.angularY
        imu.angular_velocity.z = telemetry.angularZ
        imu.linear_acceleration.x = telemetry.accX
        imu.linear_acceleration.y = telemetry.accY
        imu.linear_acceleration.z = telemetry.accZ
        self.imu_publisher.publish(imu)

    def _formatted_topic(self, parameter_name):
        template = self._required_string(parameter_name)
        if template.count('{vessel_id}') != 1:
            raise ValueError(
                f'{parameter_name} must contain one {{vessel_id}}'
            )
        return template.format(vessel_id=self.vessel_id)

    def _required_string(self, name):
        value = str(self.get_parameter(name).value).strip()
        if not value:
            raise ValueError(f'{name} must not be empty')
        return value

    def _integer(self, name):
        return int(self.get_parameter(name).value)

    def _double(self, name):
        return float(self.get_parameter(name).value)


def _quaternion_from_rpy(roll, pitch, yaw):
    """Return an ROS quaternion from roll, pitch, and ENU yaw."""
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def neutral_0361():
    """Return a neutral command for explicit external safety handling."""
    return Control0361(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


def main(args=None):
    """Run the legacy MQTT/ROS bridge."""
    rclpy.init(args=args)
    node = MQTTLegacyBridgeNode()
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
