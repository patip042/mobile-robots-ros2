#!/usr/bin/env python3

import argparse
import math
from pathlib import Path

import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message


ODOM_TOPIC = "/diff_drive_controller/odom"
GROUND_TRUTH_TOPIC = "/ground_truth/odom"
TOPICS = [ODOM_TOPIC, GROUND_TRUTH_TOPIC]


def quaternion_to_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def angle_difference(end, start):
    return math.atan2(
        math.sin(end - start),
        math.cos(end - start),
    )


def main():
    parser = argparse.ArgumentParser(
        description="Porównanie obrotu z odometrii i ground truth."
    )
    parser.add_argument(
        "bag_path",
        help="Ścieżka do katalogu nagrania rosbag.",
    )
    parser.add_argument(
        "--target-deg",
        type=float,
        default=90.0,
        help="Zadany obrót w stopniach, domyślnie 90.",
    )
    args = parser.parse_args()

    bag_path = Path(args.bag_path).expanduser().resolve()

    if not bag_path.is_dir():
        parser.error(f"Nie znaleziono katalogu nagrania: {bag_path}")

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(
            uri=str(bag_path),
            storage_id="mcap",
        ),
        rosbag2_py.ConverterOptions("", ""),
    )
    reader.set_filter(
        rosbag2_py.StorageFilter(topics=TOPICS)
    )

    measurements = {
        topic: {"first": None, "last": None, "count": 0}
        for topic in TOPICS
    }

    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        message = deserialize_message(data, Odometry)
        yaw = quaternion_to_yaw(message.pose.pose.orientation)

        measurements[topic]["count"] += 1

        if measurements[topic]["first"] is None:
            measurements[topic]["first"] = yaw

        measurements[topic]["last"] = yaw

    results = {}

    for topic in TOPICS:
        item = measurements[topic]

        if item["count"] == 0:
            raise RuntimeError(f"Brak wiadomości na topicu {topic}")

        change = angle_difference(item["last"], item["first"])
        results[topic] = change

        print(f"\n{topic}")
        print(f"  liczba pomiarów: {item['count']}")
        print(f"  kąt początkowy: {item['first']:.9f} rad")
        print(f"  kąt końcowy:    {item['last']:.9f} rad")
        print(f"  zmiana kąta:    {change:.9f} rad")
        print(f"  zmiana kąta:    {math.degrees(change):.6f} deg")

    odom = results[ODOM_TOPIC]
    ground_truth = results[GROUND_TRUTH_TOPIC]
    target = math.radians(args.target_deg)

    odom_error = abs(angle_difference(odom, ground_truth))
    target_error = abs(angle_difference(ground_truth, target))

    print("\nPORÓWNANIE")
    print(
        "  błąd odometria–ground truth: "
        f"{odom_error:.9f} rad"
    )
    print(
        "  błąd odometria–ground truth: "
        f"{math.degrees(odom_error):.6f} deg"
    )

    if abs(ground_truth) > 1e-12:
        relative_error = 100.0 * odom_error / abs(ground_truth)
        print(
            "  błąd względny odometrii:     "
            f"{relative_error:.6f} %"
        )

    print(
        f"  błąd względem zadanych {args.target_deg:g}°: "
        f"{math.degrees(target_error):.6f} deg"
    )


if __name__ == "__main__":
    main()
