# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Receive legacy MQTT 0361 commands for one simulated ROS vessel."""

import queue

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from simulation.communication.mqtt_legacy_protocol import parse_0361
from std_msgs.msg import String


class MQTTLegacyControlReceiverNode(Node):
    """Validate MQTT 0361 and publish canonical JSON inside ROS."""

    def __init__(self):
        """Create the MQTT subscriber and ROS control publisher."""
        super().__init__('mqtt_legacy_control_receiver')
        self.declare_parameter('broker_host', '127.0.0.1')
        self.declare_parameter('broker_port', 1883)
        self.declare_parameter('client_id', '')
        self.declare_parameter('vessel_id', 'vessel_1')
        self.declare_parameter('control_topic', '0361')
        self.declare_parameter('qos', 1)
        self.declare_parameter('keepalive_s', 30)
        self.declare_parameter('username', '')
        self.declare_parameter('password', '')
        self.declare_parameter(
            'ros_control_topic_template',
            '/vessels/{vessel_id}/control_0361_json',
        )

        self.broker_host = self._required_string('broker_host')
        self.broker_port = self._integer('broker_port')
        self.vessel_id = self._required_string('vessel_id')
        self.control_topic = self._required_string('control_topic')
        self.qos = self._integer('qos')
        self.keepalive_s = self._integer('keepalive_s')
        if not 1 <= self.broker_port <= 65535:
            raise ValueError('broker_port must be within [1, 65535]')
        if self.qos not in (0, 1, 2):
            raise ValueError('qos must be 0, 1, or 2')
        if self.keepalive_s <= 0:
            raise ValueError('keepalive_s must be positive')
        template = self._required_string('ros_control_topic_template')
        if template.count('{vessel_id}') != 1:
            raise ValueError(
                'ros_control_topic_template must contain one {vessel_id}'
            )
        ros_control_topic = template.format(vessel_id=self.vessel_id)
        self._command_queue = queue.Queue(maxsize=1000)
        self.control_publisher = self.create_publisher(
            String,
            ros_control_topic,
            10,
        )
        self.create_timer(0.02, self._drain_commands)
        self._mqtt_client = self._start_mqtt()
        self.get_logger().info(
            f'mqtt://{self.broker_host}:{self.broker_port}/'
            f'{self.control_topic} -> {ros_control_topic}'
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
            client_id = f'marine-ros2-0361-{self.vessel_id}'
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
        client.on_message = self._on_mqtt_message
        client.reconnect_delay_set(min_delay=1, max_delay=10)
        client.connect_async(
            self.broker_host,
            self.broker_port,
            self.keepalive_s,
        )
        client.loop_start()
        return client

    def _on_mqtt_connect(self, client, userdata, flags, reason_code):
        if int(reason_code) != 0:
            self.get_logger().error(
                f'MQTT connection rejected: {reason_code}'
            )
            return
        client.subscribe(self.control_topic, qos=self.qos)
        self.get_logger().info('MQTT connected; subscribed to 0361')

    def _on_mqtt_disconnect(self, client, userdata, reason_code):
        if int(reason_code) != 0:
            self.get_logger().warning(
                f'MQTT disconnected unexpectedly: {reason_code}'
            )

    def _on_mqtt_message(self, client, userdata, message):
        if message.topic != self.control_topic:
            return
        if len(message.payload) > 16384:
            self.get_logger().warning('ignored oversized 0361 payload')
            return
        try:
            command = parse_0361(message.payload)
        except ValueError as error:
            self.get_logger().warning(f'ignored invalid 0361: {error}')
            return
        try:
            self._command_queue.put_nowait(command.to_json())
        except queue.Full:
            self.get_logger().warning('0361 queue full; command dropped')

    def _drain_commands(self):
        while True:
            try:
                command_json = self._command_queue.get_nowait()
            except queue.Empty:
                return
            self.control_publisher.publish(String(data=command_json))

    def _required_string(self, name):
        value = str(self.get_parameter(name).value).strip()
        if not value:
            raise ValueError(f'{name} must not be empty')
        return value

    def _integer(self, name):
        return int(self.get_parameter(name).value)


def main(args=None):
    """Run the legacy MQTT control receiver."""
    rclpy.init(args=args)
    node = MQTTLegacyControlReceiverNode()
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
