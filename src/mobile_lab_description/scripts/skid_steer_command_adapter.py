#!/usr/bin/env python3
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class SkidSteerCommandAdapter(Node):
    """Konwertuje polecenia JointState na Float64MultiArray."""

    def __init__(self):
        super().__init__('skid_steer_command_adapter')
        self.command_timeout = self.declare_parameter('command_timeout', 0.5).value
        self.last_command_time = None
        self.command_publisher = self.create_publisher(
            Float64MultiArray, '/skid_steer_wheel_velocity_controller/commands', 1
        )
        self.create_subscription(
            JointState, '/cmd_joint_states_checked', self.command_callback, 1
        )
        self.create_timer(0.05, self.watchdog_callback)

    def command_callback(self, message):
        """Przekazuje prędkości w kolejności: lewe przednie, lewe tylne, prawe tylne, prawe przednie."""
        if len(message.velocity) != 4:
            self.get_logger().warning('Oczekiwano czterech prędkości kół.')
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
        """Zeruje prędkości czterech kół."""
        self.command_publisher.publish(Float64MultiArray(data=[0.0] * 4))
        self.last_command_time = None


def main(args=None):
    rclpy.init(args=args)
    node = SkidSteerCommandAdapter()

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
