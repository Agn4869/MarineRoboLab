# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Control twin thrusters interactively from a terminal."""

import select
import sys
import termios
import time
import tty

from marine_hardware.teleop.keyboard_thrust import KeyboardThrustMapper
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64


class KeyboardControlNode(Node):
    """Continuously publish the most recently selected manual command."""

    def __init__(self) -> None:
        super().__init__('keyboard_control')
        self.declare_parameter(
            'left_thrust_topic',
            '/wamv/thrusters/left/thrust',
        )
        self.declare_parameter(
            'right_thrust_topic',
            '/wamv/thrusters/right/thrust',
        )
        self.declare_parameter('forward_thrust', 3000.0)
        self.declare_parameter('turn_thrust', 1500.0)
        self.declare_parameter('maximum_thrust', 3000.0)
        self.declare_parameter('publish_rate', 10.0)

        left_topic = str(self.get_parameter('left_thrust_topic').value)
        right_topic = str(self.get_parameter('right_thrust_topic').value)
        self.publish_rate = max(
            1.0,
            float(self.get_parameter('publish_rate').value),
        )
        self.mapper = KeyboardThrustMapper(
            forward_thrust_n=float(
                self.get_parameter('forward_thrust').value
            ),
            turn_thrust_n=float(
                self.get_parameter('turn_thrust').value
            ),
            maximum_thrust_n=float(
                self.get_parameter('maximum_thrust').value
            ),
        )
        self.left_command = 0.0
        self.right_command = 0.0
        self.left_publisher = self.create_publisher(Float64, left_topic, 10)
        self.right_publisher = self.create_publisher(
            Float64,
            right_topic,
            10,
        )
        self.get_logger().info(
            f'keyboard thrust: {left_topic}, {right_topic}; '
            f'rate={self.publish_rate:.0f} Hz'
        )
        self.get_logger().warning(
            'Manual teleop publishes directly to thrusters; stop other '
            'controllers before use.'
        )

    def publish_thrust(self, left_n: float, right_n: float) -> None:
        """Publish one left/right thrust pair."""
        left_message = Float64()
        left_message.data = float(left_n)
        right_message = Float64()
        right_message.data = float(right_n)
        self.left_publisher.publish(left_message)
        self.right_publisher.publish(right_message)

    def stop(self) -> None:
        """Select and publish the neutral command."""
        self.left_command = 0.0
        self.right_command = 0.0
        self.publish_thrust(0.0, 0.0)

    def run(self) -> None:
        """Read terminal keys and republish the active command."""
        if not sys.stdin.isatty():
            raise RuntimeError('keyboard_control requires an interactive TTY')
        print(
            '\nControls:\n'
            '  w: forward\n'
            '  s: backward\n'
            '  a: turn left\n'
            '  d: turn right\n'
            '  space: stop\n'
            '  q: stop and quit\n'
        )
        file_descriptor = sys.stdin.fileno()
        previous_settings = termios.tcgetattr(file_descriptor)
        period = 1.0 / self.publish_rate
        try:
            tty.setcbreak(file_descriptor)
            while rclpy.ok():
                readable, _, _ = select.select(
                    [sys.stdin],
                    [],
                    [],
                    period,
                )
                if readable:
                    command = self.mapper.command_for_key(
                        sys.stdin.read(1)
                    )
                    if command is not None:
                        self.left_command = command.left_n
                        self.right_command = command.right_n
                        print(command.label)
                        if command.should_quit:
                            self.stop()
                            return
                self.publish_thrust(
                    self.left_command,
                    self.right_command,
                )
        finally:
            termios.tcsetattr(
                file_descriptor,
                termios.TCSADRAIN,
                previous_settings,
            )


def main(args=None) -> None:
    """Run the interactive keyboard-control node."""
    rclpy.init(args=args)
    node = KeyboardControlNode()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        time.sleep(0.1)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
