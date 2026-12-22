#!/usr/bin/env python3
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class JointStateCommandAdapter(Node):
    """Konwertuje polecenia JointState na Float64MultiArray."""

    def __init__(self):
        super().__init__('joint_state_command_adapter')
        self.command_timeout = self.declare_parameter('command_timeout', 0.5).value
        self.last_command_time = None
        self.command_publisher = self.create_publisher(
            Float64MultiArray, '/wheel_velocity_controller/commands', 1
        )
        self.create_subscription(
            JointState, '/cmd_joint_states_checked', self.command_callback, 1
        )
        self.create_timer(0.05, self.watchdog_callback)

    def command_callback(self, message):
        """Przekazuje prędkości w kolejności: lewe koło, prawe koło."""
        if len(message.velocity) != 2:
            self.get_logger().warning('Oczekiwano dwóch prędkości kół.')
            return

        if not all(map(math.isfinite, message.velocity)):
            self.get_logger().warning('Nieprawidłowa wartość prędkości.')
            self.publish_stop()
            return

        self.command_publisher.publish(Float64MultiArray(data=list(message.velocity)))
        self.last_command_time = self.get_clock().now()

    def watchdog_callback(self):
        """Kontroluje czas od ostatniego polecenia."""
        if self.last_command_time is None:
            return

        elapsed = (self.get_clock().now() - self.last_command_time).nanoseconds / 1e9

        if elapsed > self.command_timeout:
            self.publish_stop()
            self.get_logger().warning('Przekroczono czas oczekiwania na polecenie.')

    def publish_stop(self):
        """Zeruje prędkości obu kół."""
        self.command_publisher.publish(Float64MultiArray(data=[0.0, 0.0]))
        self.last_command_time = None


def main(args=None):
    rclpy.init(args=args)
    node = JointStateCommandAdapter()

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
