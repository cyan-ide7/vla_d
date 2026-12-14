#!/usr/bin/env python3
"""Brief read-only probe of the ROS inputs used by the VLA tracker and relay."""
from __future__ import annotations

import sys
import time

import rclpy
from drone_city_nav.msg import NavigationHealth, VehicleNavigationState
from px4_msgs.msg import VehicleAttitude
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import PointCloud2


def main() -> None:
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
    qos_health = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    topics = {
        "/stereo_depth/points": (PointCloud2, qos_profile_sensor_data),
        "/drone_city_nav/vehicle_state": (VehicleNavigationState, qos_profile_sensor_data),
        "/fmu/out/vehicle_attitude": (VehicleAttitude, qos_profile_sensor_data),
        "/drone_city_nav/mppi/navigation_health": (NavigationHealth, qos_health),
    }
    counts = {name: 0 for name in topics}
    last_stamp = {name: None for name in topics}

    def callback(topic: str):
        def receive(msg) -> None:
            counts[topic] += 1
            if topic == "/stereo_depth/points":
                s = msg.header.stamp
                last_stamp[topic] = s.sec + s.nanosec * 1e-9
            elif topic == "/drone_city_nav/vehicle_state":
                s = msg.stamp
                last_stamp[topic] = s.sec + s.nanosec * 1e-9
            elif topic == "/fmu/out/vehicle_attitude":
                last_stamp[topic] = msg.timestamp_sample * 1e-6
            elif topic == "/drone_city_nav/mppi/navigation_health":
                last_stamp[topic] = msg.mission_epoch
        return receive

    rclpy.init()
    node = Node("vla_ros_topic_probe")
    for topic, (msg_type, qos) in topics.items():
        node.create_subscription(msg_type, topic, callback(topic), qos)
    start = time.monotonic()
    end = start + duration
    while rclpy.ok() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    elapsed = max(time.monotonic() - start, 1e-6)
    for topic in topics:
        n = counts[topic]
        print(f"ROS_PROBE topic={topic} count={n} rate_hz={n / elapsed:.2f} last_stamp={last_stamp[topic]}", flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
