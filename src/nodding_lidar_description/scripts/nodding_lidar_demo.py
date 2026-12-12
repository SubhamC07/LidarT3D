#!/usr/bin/env python3
"""Single-crank, closed-loop kinematic state source. Does not command hardware."""
import math
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from nodding_lidar_kinematics import crank_rocker_joint_positions


class CrankDrivenMotion(Node):
    def __init__(self):
        super().__init__('nodding_lidar_demo')
        self.f = float(self.declare_parameter('frequency_hz', 0.03).value)
        self.direction = int(self.declare_parameter('direction', 1).value)
        self.crank_radius = float(
            self.declare_parameter('crank_radius_m', 0.0304955097469).value
        )
        self.rocker_radius = float(
            self.declare_parameter('rocker_radius_m', 0.036).value
        )
        self.coupler_length = float(
            self.declare_parameter('coupler_length_m', 0.092010998719).value
        )
        self.ground_length = float(
            self.declare_parameter('ground_length_m', 0.09).value
        )
        self.crank_zero_angle = float(
            self.declare_parameter('crank_zero_angle_rad', 0.0604668184513).value
        )
        self.input_mode = str(self.declare_parameter('input_mode', 'continuous').value)
        self.gazebo_control = bool(self.declare_parameter('gazebo_control', False).value)
        self.publish_wheel_states = bool(
            self.declare_parameter('publish_wheel_states', False).value
        )
        self.use_gazebo_wheel_states = bool(
            self.declare_parameter('use_gazebo_wheel_states', False).value
        )
        rate = float(self.declare_parameter('publish_rate_hz', 100.0).value)
        dimensions = (self.crank_radius, self.rocker_radius, self.coupler_length,
                      self.ground_length, self.crank_zero_angle, rate)
        if not (all(math.isfinite(x) for x in dimensions)
                and rate > 0 and self.direction in (-1, 1)
                and all(x > 0 for x in dimensions[:4])):
            raise ValueError('Invalid crank speed, direction, dimensions, or publish rate')
        self._validate_frequency(self.f)
        if self.input_mode not in ('continuous', 'command'):
            raise ValueError('input_mode must be continuous or command')
        self.manual_offset = 0.0
        self.phase = 0.0
        self.last_update = self.get_clock().now()
        self.add_on_set_parameters_callback(self._on_parameters_set)
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.wheel_positions = {'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0}
        if self.use_gazebo_wheel_states:
            self.create_subscription(
                JointState, '/gazebo_joint_states', self.update_wheel_states, 10
            )
        if self.gazebo_control:
            joints = ('pinion_joint', 'crank_joint', 'rod_visual_joint')
            self.gazebo_pubs = {
                name: self.create_publisher(
                    Float64, f'/model/nodding_lidar/{name}/cmd_pos', 10
                )
                for name in joints
            }
        if self.input_mode == 'command':
            self.create_subscription(Float64, 'crank_angle_command', self.set_crank, 10)
        self.timer = self.create_timer(1/rate, self.tick)
        self.get_logger().info(f'Crank input: {self.input_mode}; {60*self.f:g} RPM in continuous mode')

    def _validate_frequency(self, frequency):
        if not math.isfinite(frequency) or frequency <= 0:
            raise ValueError('frequency_hz must be a finite value greater than zero')
        samples = 720
        step = 2*math.pi/samples
        previous, _, _ = crank_rocker_joint_positions(
            0.0, self.crank_radius, self.rocker_radius, self.coupler_length,
            self.ground_length, self.crank_zero_angle
        )
        max_rocker_speed_ratio = 0.0
        for index in range(1, samples + 1):
            current, _, _ = crank_rocker_joint_positions(
                index*step, self.crank_radius, self.rocker_radius,
                self.coupler_length, self.ground_length, self.crank_zero_angle
            )
            max_rocker_speed_ratio = max(
                max_rocker_speed_ratio, abs(current-previous)/step
            )
            previous = current
        if 2*math.pi*frequency*max_rocker_speed_ratio > 4.0:
            raise ValueError('Motor frequency may exceed the URDF rocker velocity limit')

    def _advance_phase(self, now):
        elapsed = (now-self.last_update).nanoseconds*1e-9
        if elapsed > 0:
            self.phase += self.direction*2*math.pi*self.f*elapsed
        self.last_update = now

    def _on_parameters_set(self, parameters):
        frequency = next((parameter.value for parameter in parameters
                          if parameter.name == 'frequency_hz'), None)
        if frequency is None:
            return SetParametersResult(successful=True)
        try:
            self._validate_frequency(float(frequency))
        except (TypeError, ValueError) as error:
            return SetParametersResult(successful=False, reason=str(error))
        if self.input_mode == 'continuous':
            self._advance_phase(self.get_clock().now())
            self.f = float(frequency)
        return SetParametersResult(successful=True)

    def set_crank(self, msg):
        # Command is radians relative to the initial neutral pose, not hardware control.
        if math.isfinite(msg.data):
            self.manual_offset = float(msg.data)

    def update_wheel_states(self, msg):
        for name, position in zip(msg.name, msg.position):
            if name in self.wheel_positions and math.isfinite(position):
                self.wheel_positions[name] = position

    def tick(self):
        now = self.get_clock().now()
        if self.input_mode == 'continuous':
            self._advance_phase(now)
            delta_q = self.phase
        else:
            delta_q = self.manual_offset
        rocker, crank, coupler = crank_rocker_joint_positions(
            delta_q, self.crank_radius, self.rocker_radius,
            self.coupler_length, self.ground_length, self.crank_zero_angle
        )
        msg = JointState()
        msg.header.stamp = now.to_msg()
        msg.name = ['pinion_joint', 'crank_joint', 'rod_visual_joint']
        msg.position = [rocker, crank, coupler]
        if self.publish_wheel_states:
            msg.name.extend(('left_wheel_joint', 'right_wheel_joint'))
            msg.position.extend((
                self.wheel_positions['left_wheel_joint'],
                self.wheel_positions['right_wheel_joint'],
            ))
        self.pub.publish(msg)
        if self.gazebo_control:
            gazebo_positions = {
                'pinion_joint': rocker,
                'crank_joint': crank,
                'rod_visual_joint': coupler,
            }
            for name, publisher in self.gazebo_pubs.items():
                command = Float64()
                command.data = gazebo_positions[name]
                publisher.publish(command)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CrankDrivenMotion()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
