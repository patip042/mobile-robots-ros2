#!/usr/bin/env python3
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class SwerveDriveCommandAdapter(Node):
    """Rozdziela polecenia JointState na prędkości kół i kąty zwrotnic."""

    def __init__(self):
        super().__init__('swerve_drive_command_adapter')
        self.command_timeout = self.declare_parameter('command_timeout', 0.5).value
        self.wheel_velocity_limit = self.declare_parameter('wheel_velocity_limit', 7.88).value
        self.steering_limit = self.declare_parameter('steering_limit', 1.58).value
        self.last_command_time = None

        self.wheel_publisher = self.create_publisher(
            Float64MultiArray, '/swerve_wheel_velocity_controller/commands', 1
        )
        self.steering_publisher = self.create_publisher(
            Float64MultiArray, '/swerve_steering_position_controller/commands', 1
        )
        self.create_subscription(
            JointState, '/cmd_joint_states_checked', self.command_callback, 1
        )
        self.create_timer(0.05, self.watchdog_callback)

    def optimize_module(self, velocity, angle):
        """Normalizuje kąt zwrotnicy. Odwraca napęd przy zmianie kąta o pi."""
        angle = math.atan2(math.sin(angle), math.cos(angle))

        if angle > self.steering_limit:
            angle -= math.pi
            velocity = -velocity
        elif angle < -self.steering_limit:
            angle += math.pi
            velocity = -velocity

        angle = max(-self.steering_limit, min(self.steering_limit, angle))
        velocity = max(-self.wheel_velocity_limit, min(self.wheel_velocity_limit, velocity))

        return velocity, angle

    def command_callback(self, message):
        """Odczytuje cztery prędkości i kąty. Przekazuje polecenia do kontrolerów."""
        if len(message.velocity) != 4 or len(message.position) != 4:
            self.get_logger().warning('Oczekiwano czterech prędkości i czterech pozycji.')
            self.publish_stop()
            return

        values = list(message.velocity) + list(message.position)

        if not all(map(math.isfinite, values)):
            self.get_logger().warning('Nieprawidłowa wartość polecenia.')
            self.publish_stop()
            return

        wheel_velocities = []
        steering_positions = []

        for velocity, angle in zip(message.velocity, message.position):
            velocity, angle = self.optimize_module(velocity, angle)
            wheel_velocities.append(velocity)
            steering_positions.append(angle)

        self.steering_publisher.publish(Float64MultiArray(data=steering_positions))
        self.wheel_publisher.publish(Float64MultiArray(data=wheel_velocities))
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
    node = SwerveDriveCommandAdapter()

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
