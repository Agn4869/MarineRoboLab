# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Run one ROS 2 S175 vessel that follows operator waypoint paths."""

import math
import time

from nav_msgs.msg import Odometry
from nav_msgs.msg import Path

import numpy as np

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from simulation.communication.mqtt_legacy_protocol import Control0361
from simulation.communication.mqtt_legacy_protocol import parse_0361
from simulation.control.pid import PIDController
from simulation.core.angles import shortest_angle_difference_rad
from simulation.core.simulator_3dof import PlanarSimulator3DOF
from simulation.core.simulator_3dof import SimulationState3DOF
from simulation.core.simulator_3dof import state_to_ros
from simulation.dynamics.s175_identified_3dof import (
    S175IdentifiedFull3DOF,
)
from simulation.dynamics.s175_identified_3dof import S175PwmRudderCommand
from simulation.guidance.los import LineOfSightGuidance
from simulation.planning.waypoint_path import Waypoint
from simulation.planning.waypoint_path import WaypointPath
from simulation.planning.waypoint_path import WaypointTracker
from std_msgs.msg import String


class S175WaypointClosedLoop:
    """Combine waypoint switching, LOS, PID and the S175 plant."""

    def __init__(
        self,
        *,
        dt=0.02,
        pwm_us=1400.0,
        heading_kp=1.0,
        heading_ki=0.0,
        heading_kd=1.5,
        rudder_limit_deg=25.0,
        lookahead_distance_m=3.0,
        acceptance_radius_m=3.0,
        switch_distance_m=0.5,
        initial_surge_m_s=0.4,
    ):
        """Create the deterministic single-vessel closed loop."""
        self.dt = _positive(dt, 'dt')
        self.pwm_us = float(pwm_us)
        self.acceptance_radius_m = _positive(
            acceptance_radius_m,
            'acceptance_radius_m',
        )
        self.switch_distance_m = _nonnegative(
            switch_distance_m,
            'switch_distance_m',
        )
        rudder_limit_rad = math.radians(
            _positive(rudder_limit_deg, 'rudder_limit_deg')
        )
        self.guidance = LineOfSightGuidance(
            _positive(lookahead_distance_m, 'lookahead_distance_m')
        )
        self.heading_controller = PIDController(
            kp=float(heading_kp),
            ki=float(heading_ki),
            kd=float(heading_kd),
            output_limits=(-rudder_limit_rad, rudder_limit_rad),
        )
        self.simulator = PlanarSimulator3DOF(S175IdentifiedFull3DOF())
        self.state = SimulationState3DOF(
            pose_ned=np.zeros(3, dtype=float),
            velocity_frd=np.array(
                [float(initial_surge_m_s), 0.0, 0.0],
                dtype=float,
            ),
        )
        self.tracker = None
        self.active = False
        self.completed = False
        self.last_rudder_angle_rad = 0.0

    def set_path_enu(self, points_enu):
        """Start a new route from the current pose to ROS ENU points."""
        current_north, current_east = self.state.pose_ned[:2]
        waypoints = [Waypoint(
            north_m=float(current_north),
            east_m=float(current_east),
            acceptance_radius_m=self.acceptance_radius_m,
        )]

        for east_m, north_m in points_enu:
            east_m = float(east_m)
            north_m = float(north_m)
            if not math.isfinite(east_m) or not math.isfinite(north_m):
                raise ValueError('waypoint coordinates must be finite')
            previous = waypoints[-1]
            separation = math.hypot(
                east_m - previous.east_m,
                north_m - previous.north_m,
            )
            if separation < 0.1:
                continue
            waypoints.append(Waypoint(
                north_m=north_m,
                east_m=east_m,
                acceptance_radius_m=self.acceptance_radius_m,
            ))

        if len(waypoints) < 2:
            raise ValueError('path must contain a point away from the vessel')

        self.tracker = WaypointTracker(
            WaypointPath(waypoints),
            switch_distance_m=self.switch_distance_m,
        )
        self.heading_controller.reset()
        self.active = True
        self.completed = False
        self.last_rudder_angle_rad = 0.0

    def step(self):
        """Advance the active waypoint mission by one fixed time step."""
        if not self.active or self.tracker is None:
            return self.state

        position_ne = self.state.pose_ned[:2]
        self.tracker.update(position_ne)
        if self.tracker.finished:
            self._finish()
            return self.state

        guidance_command = self.guidance.calculate(
            position_ne,
            self.tracker.current_segment,
        )
        error_rad = shortest_angle_difference_rad(
            guidance_command.desired_course_rad,
            self.state.pose_ned[2],
        )
        self.last_rudder_angle_rad = self.heading_controller.update(
            error_rad,
            self.dt,
        )
        command = S175PwmRudderCommand(
            pwm_us=self.pwm_us,
            rudder_angle_rad=self.last_rudder_angle_rad,
        )
        self.state = self.simulator.step(self.state, command, self.dt)
        return self.state

    def step_direct(self, command):
        """Advance one step with a validated direct S175 command."""
        if not isinstance(command, S175PwmRudderCommand):
            raise TypeError('command must be an S175PwmRudderCommand')
        self.last_rudder_angle_rad = command.rudder_angle_rad
        self.state = self.simulator.step(self.state, command, self.dt)
        self.active = False
        self.completed = False
        return self.state

    def cancel_path(self):
        """Cancel waypoint guidance while preserving vessel velocity."""
        self.tracker = None
        self.active = False
        self.completed = False
        self.heading_controller.reset()

    def halt(self):
        """Stop the simulated vessel and cancel its active path."""
        self.cancel_path()
        self.state = SimulationState3DOF(
            pose_ned=self.state.pose_ned.copy(),
            velocity_frd=np.zeros(3, dtype=float),
        )
        self.last_rudder_angle_rad = 0.0

    @property
    def target_distance_m(self):
        """Return distance to the active target, or zero after completion."""
        if self.tracker is None or self.tracker.finished:
            return 0.0
        return self.tracker.distance_to_target(self.state.pose_ned[:2])

    def _finish(self):
        self.state = SimulationState3DOF(
            pose_ned=self.state.pose_ned.copy(),
            velocity_frd=np.zeros(3, dtype=float),
        )
        self.active = False
        self.completed = True
        self.last_rudder_angle_rad = 0.0


class S175WaypointDemoNode(Node):
    """Expose the closed loop through one Path input and Odometry output."""

    def __init__(self):
        """Create topics, parameters and fixed-rate timers."""
        super().__init__('s175_waypoint_demo')
        self.declare_parameter('vessel_id', 'vessel_1')
        self.declare_parameter(
            'path_topic_template',
            '/vessels/{vessel_id}/waypoint_path',
        )
        self.declare_parameter(
            'odometry_topic_template',
            '/vessels/{vessel_id}/odometry',
        )
        self.declare_parameter(
            'control_topic_template',
            '/vessels/{vessel_id}/control_0361_json',
        )
        self.declare_parameter('simulation_dt_s', 0.02)
        self.declare_parameter('odometry_period_s', 0.1)
        self.declare_parameter('pwm_us', 1400.0)
        self.declare_parameter('heading_kp', 1.0)
        self.declare_parameter('heading_ki', 0.0)
        self.declare_parameter('heading_kd', 1.5)
        self.declare_parameter('rudder_limit_deg', 25.0)
        self.declare_parameter('lookahead_distance_m', 3.0)
        self.declare_parameter('acceptance_radius_m', 3.0)
        self.declare_parameter('switch_distance_m', 0.5)
        self.declare_parameter('initial_surge_m_s', 0.4)
        self.declare_parameter('control_timeout_s', 0.75)
        self.declare_parameter('direct_pwm_us', 1400.0)
        self.declare_parameter('direct_rudder_limit_deg', 25.0)

        vessel_id = self._string_parameter('vessel_id')
        path_topic = self._string_parameter(
            'path_topic_template'
        ).format(vessel_id=vessel_id)
        odometry_topic = self._string_parameter(
            'odometry_topic_template'
        ).format(vessel_id=vessel_id)
        control_topic = self._string_parameter(
            'control_topic_template'
        ).format(vessel_id=vessel_id)
        simulation_dt_s = self._double_parameter('simulation_dt_s')

        self.vessel_id = vessel_id
        self.loop = S175WaypointClosedLoop(
            dt=simulation_dt_s,
            pwm_us=self._double_parameter('pwm_us'),
            heading_kp=self._double_parameter('heading_kp'),
            heading_ki=self._double_parameter('heading_ki'),
            heading_kd=self._double_parameter('heading_kd'),
            rudder_limit_deg=self._double_parameter('rudder_limit_deg'),
            lookahead_distance_m=self._double_parameter(
                'lookahead_distance_m'
            ),
            acceptance_radius_m=self._double_parameter(
                'acceptance_radius_m'
            ),
            switch_distance_m=self._double_parameter(
                'switch_distance_m'
            ),
            initial_surge_m_s=self._double_parameter(
                'initial_surge_m_s'
            ),
        )
        self._completion_reported = False
        self.control_timeout_s = _positive(
            self._double_parameter('control_timeout_s'),
            'control_timeout_s',
        )
        self.direct_pwm_us = _positive(
            self._double_parameter('direct_pwm_us'),
            'direct_pwm_us',
        )
        self.direct_rudder_limit_deg = _positive(
            self._double_parameter('direct_rudder_limit_deg'),
            'direct_rudder_limit_deg',
        )
        self._direct_mode = False
        self._direct_command = None
        self._last_control_time_s = 0.0
        self._control_timeout_reported = False
        self.odometry_publisher = self.create_publisher(
            Odometry,
            odometry_topic,
            10,
        )
        self.path_subscription = self.create_subscription(
            Path,
            path_topic,
            self._on_path,
            10,
        )
        self.control_subscription = self.create_subscription(
            String,
            control_topic,
            self._on_control,
            10,
        )
        self.create_timer(simulation_dt_s, self._step)
        self.create_timer(
            self._double_parameter('odometry_period_s'),
            self._publish_odometry,
        )
        self.get_logger().info(
            f'{vessel_id} ready: {path_topic} or {control_topic} '
            f'-> {odometry_topic}'
        )

    def _on_path(self, message):
        points_enu = [
            (pose.pose.position.x, pose.pose.position.y)
            for pose in message.poses
        ]
        try:
            self.loop.set_path_enu(points_enu)
        except ValueError as error:
            self.get_logger().warning(str(error))
            return
        self._completion_reported = False
        self._direct_mode = False
        self._direct_command = None
        self.get_logger().info(
            f'accepted {len(points_enu)} waypoint(s) for {self.vessel_id}'
        )

    def _on_control(self, message):
        try:
            protocol_command = parse_0361(message.data)
            direct_command = s175_command_from_0361(
                protocol_command,
                pwm_us=self.direct_pwm_us,
                rudder_limit_deg=self.direct_rudder_limit_deg,
            )
        except ValueError as error:
            self.get_logger().warning(f'ignored invalid 0361: {error}')
            return
        if not self._direct_mode:
            self.loop.cancel_path()
        self._direct_mode = True
        self._direct_command = direct_command
        self._last_control_time_s = time.monotonic()
        self._control_timeout_reported = False
        if direct_command is None:
            self.loop.halt()

    def _step(self):
        if self._direct_mode:
            command_age_s = time.monotonic() - self._last_control_time_s
            if command_age_s > self.control_timeout_s:
                self.loop.halt()
                self._direct_mode = False
                self._direct_command = None
                if not self._control_timeout_reported:
                    self.get_logger().warning(
                        '0361 command timed out; simulated vessel stopped'
                    )
                    self._control_timeout_reported = True
                return
            if self._direct_command is not None:
                self.loop.step_direct(self._direct_command)
            return
        was_active = self.loop.active
        self.loop.step()
        if (
            was_active
            and self.loop.completed
            and not self._completion_reported
        ):
            self._completion_reported = True
            self.get_logger().info('waypoint mission completed')

    def _publish_odometry(self):
        pose_enu, velocity_flu = state_to_ros(self.loop.state)
        message = Odometry()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'map'
        message.child_frame_id = f'{self.vessel_id}/base_link'
        message.pose.pose.position.x = float(pose_enu[0])
        message.pose.pose.position.y = float(pose_enu[1])
        message.pose.pose.orientation.z = math.sin(pose_enu[2] * 0.5)
        message.pose.pose.orientation.w = math.cos(pose_enu[2] * 0.5)
        message.twist.twist.linear.x = float(velocity_flu[0])
        message.twist.twist.linear.y = float(velocity_flu[1])
        message.twist.twist.angular.z = float(velocity_flu[2])
        self.odometry_publisher.publish(message)

    def _string_parameter(self, name):
        return self.get_parameter(name).get_parameter_value().string_value

    def _double_parameter(self, name):
        return self.get_parameter(name).get_parameter_value().double_value


def s175_command_from_0361(
    command,
    *,
    pwm_us=1400.0,
    rudder_limit_deg=25.0,
):
    """Map percent-based 0361 fields to the fixed-workpoint S175."""
    if not isinstance(command, Control0361):
        raise TypeError('command must be a Control0361')
    pwm_us = float(pwm_us)
    rudder_limit_deg = _positive(
        rudder_limit_deg,
        'rudder_limit_deg',
    )
    if not math.isfinite(pwm_us):
        raise ValueError('pwm_us must be finite')
    throttle_percent = 0.5 * (command.accL + command.accR)
    if throttle_percent <= 0.0:
        return None
    rudder_percent = 0.5 * (command.rudderL + command.rudderR)
    rudder_angle_rad = math.radians(
        rudder_limit_deg * rudder_percent / 100.0
    )
    return S175PwmRudderCommand(
        pwm_us=pwm_us,
        rudder_angle_rad=rudder_angle_rad,
    )


def _positive(value, name):
    number = float(value)
    if not math.isfinite(number) or number <= 0.0:
        raise ValueError(f'{name} must be finite and positive')
    return number


def _nonnegative(value, name):
    number = float(value)
    if not math.isfinite(number) or number < 0.0:
        raise ValueError(f'{name} must be finite and non-negative')
    return number


def main(args=None):
    """Run the single-vessel waypoint demo node."""
    rclpy.init(args=args)
    node = S175WaypointDemoNode()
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
