#!/usr/bin/env python3
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class AckermannCommandAdapter(Node):
    """Rozdziela polecenia JointState na prędkości kół i kąty zwrotnic."""

    def __init__(self):
        super().__init__('ackermann_command_adapter')
        self.command_timeout = self.declare_parameter('command_timeout', 0.5).value
        self.steering_limit = self.declare_parameter('steering_limit', 1.58).value
        self.last_command_time = None

        self.wheel_publisher = self.create_publisher(
            Float64MultiArray, '/ackermann_wheel_velocity_controller/commands', 1
        )
        self.steering_publisher = self.create_publisher(
            Float64MultiArray, '/ackermann_steering_position_controller/commands', 1
        )
        self.create_subscription(
            JointState, '/cmd_joint_states_checked', self.command_callback, 1
        )
        self.create_timer(0.05, self.watchdog_callback)

    def command_callback(self, message):
        """Odczytuje cztery prędkości kół. Przekazuje kąty przednich zwrotnic."""
        if len(message.velocity) != 4 or len(message.position) != 4:
            self.get_logger().warning('Oczekiwano czterech prędkości i czterech pozycji.')
            self.publish_stop()
            return

        wheel_velocities = list(message.velocity)
        steering_positions = [message.position[0], message.position[3]]

        if not all(map(math.isfinite, wheel_velocities + steering_positions)):
            self.get_logger().warning('Nieprawidłowa wartość polecenia.')
            self.publish_stop()
            return

        limit = self.steering_limit
        steering_positions = [
            max(-limit, min(limit, angle)) for angle in steering_positions
        ]

        self.wheel_publisher.publish(Float64MultiArray(data=wheel_velocities))
        self.steering_publisher.publish(Float64MultiArray(data=steering_positions))
        self.last_command_time = self.get_clock().now()

    def watchdog_callback(self):
        """Sprawdza czas od ostatniego polecenia. Zatrzymuje napęd po przekroczeniu limitu."""
        if self.last_command_time is None:
            return

        elapsed = (self.get_clock().now() - self.last_command_time).nanoseconds / 1e9

        if elapsed > self.command_timeout:
            self.publish_stop()
            self.get_logger().warning('Przekroczono czas oczekiwania na polecenie.')

    def publish_stop(self):
        """Zeruje prędkości czterech kół. Zachowuje ostatnie ustawienie zwrotnic."""
        self.wheel_publisher.publish(Float64MultiArray(data=[0.0] * 4))
        self.last_command_time = None


def main(args=None):
    rclpy.init(args=args)
    node = AckermannCommandAdapter()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish_stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
