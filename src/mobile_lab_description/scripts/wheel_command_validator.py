#!/usr/bin/env python3
from copy import deepcopy
from time import monotonic

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState


ROBOT_LIMITS = {
    1: {"velocity": 20.0, "position": 0.0},
    2: {"velocity": 20.0, "position": 0.0},
    3: {"velocity": 7.88, "position": 1.58},
    4: {"velocity": 7.88, "position": 1.58},
    5: {"velocity": 7.88, "position": 0.0},
}
WHEEL_NAMES = tuple(f"{side}_wheel_joint" for side in (
    "front_left", "rear_left", "rear_right", "front_right"
))


class WheelCommandValidator(Node):
    def __init__(self):
        """Konfiguruje profil robota oraz tematy poleceń kół."""
        super().__init__("wheel_command_validator")
        self.station = self.declare_parameter("station", 4).value
        if self.station not in ROBOT_LIMITS:
            raise ValueError(f"Nieobsługiwane stanowisko: {self.station}")
        self.wheel_names = ("left_wheel_joint", "right_wheel_joint") if self.station == 1 else WHEEL_NAMES
        self.command_publisher = self.create_publisher(JointState, "/cmd_joint_states_checked", 1)
        self.create_subscription(JointState, "/cmd_joint_states", self.command_callback, 1)

        self.last_valid_command = None
        self.last_command_time = None
        self.command_timeout = 0.5
        self.watchdog_timer = self.create_timer(0.05, self.watchdog_callback)

    def watchdog_callback(self):
        """Kontroluje czas od ostatniego polecenia.
        Po utracie komunikacji zatrzymuje koła i usuwa zapamiętaną komendę."""
        if self.last_valid_command is None or self.last_command_time is None:
            return

        if monotonic() - self.last_command_time >= self.command_timeout:
            stop_command = deepcopy(self.last_valid_command)
            stop_command.velocity = [0.0] * len(self.wheel_names)
            self.command_publisher.publish(stop_command)
            self.last_valid_command = None
            self.last_command_time = None

    def command_callback(self, message):
        """Sprawdza poprawność otrzymanego polecenia.
        Przy przekroczeniu limitu zachowuje ostatnią poprawną komendę."""

        self.watchdog_callback()

        if message.name and tuple(message.name) != self.wheel_names:
            self.get_logger().warning("odrzucono komendę — niepoprawne nazwy lub kolejność kół")
            return
        if message.effort:
            self.get_logger().warning("odrzucono komendę — effort ma być puste")
            return

        # S3 i S4: pierwsze cztery wartości odpowiadają napędom kół.
        if self.station in (3, 4) and len(message.velocity) > 4:
            message.velocity = message.velocity[:4]

        for field, limit in ROBOT_LIMITS[self.station].items():
            values = getattr(message, field)
            if field == "position" and limit == 0.0 and len(values) == 0:
                continue
            if len(values) != len(self.wheel_names):
                self.get_logger().warning(f"{field} — oczekiwano {len(self.wheel_names)} wartości, jest {len(values)}")
                return
            for wheel, value in zip(self.wheel_names, values):
                bound = limit
                if self.station == 3 and field == "position" and wheel.startswith("rear_"):
                    bound = 0.0
                if not -bound <= value <= bound:
                    self.get_logger().warning(f"{field}/{wheel} — {value} poza zakresem ±{bound}")
                    if self.last_valid_command is not None:
                        self.last_command_time = monotonic()
                        self.command_publisher.publish(self.last_valid_command)
                    return

        self.last_valid_command = deepcopy(message)
        self.last_command_time = monotonic()
        self.command_publisher.publish(message)


if __name__ == "__main__":
    rclpy.init()
    node = WheelCommandValidator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
