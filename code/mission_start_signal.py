#!/usr/bin/env python3
"""Publish a reliable, durable one-way signal to permit VLA simulation takeoff."""
from __future__ import annotations

import argparse
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("topic", nargs="?", default="/drone_city_nav/mission_start")
    parser.add_argument("--timeout-s", type=float, default=10.0)
    args = parser.parse_args()

    rclpy.init()
    node = Node("vla_mission_start_signal")
    qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    publisher = node.create_publisher(Bool, args.topic, qos)
    try:
        deadline = time.monotonic() + args.timeout_s
        while rclpy.ok() and publisher.get_subscription_count() == 0:
            if time.monotonic() >= deadline:
                node.get_logger().error(
                    f"MISSION_START_SIGNAL_FAILED no_subscriber topic={args.topic}"
                )
                return 2
            rclpy.spin_once(node, timeout_sec=0.1)

        message = Bool()
        message.data = True
        for _ in range(3):
            publisher.publish(message)
            rclpy.spin_once(node, timeout_sec=0.1)
        node.get_logger().info(
            f"MISSION_START_SIGNAL_PUBLISHED topic={args.topic} "
            f"subscribers={publisher.get_subscription_count()}"
        )
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
