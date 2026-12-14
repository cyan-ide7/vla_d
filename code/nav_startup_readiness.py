#!/usr/bin/env python3
"""Wait for the VLA inputs and navigation bootstrap before permitting simulated takeoff."""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import rclpy
from drone_city_nav.msg import NavigationHealth, VehicleNavigationState
from px4_msgs.msg import VehicleAttitude
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import PointCloud2


class ReadinessProbe(Node):
    def __init__(self) -> None:
        super().__init__("vla_takeoff_readiness_probe")
        self.attitude_count = 0
        self.cloud_count = 0
        self.last_attitude_wall: float | None = None
        self.last_cloud_wall: float | None = None
        self.last_state_wall: float | None = None
        self.state: VehicleNavigationState | None = None
        self.health: NavigationHealth | None = None
        health_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(VehicleAttitude, "/fmu/out/vehicle_attitude", self.on_attitude,
                                 qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "/stereo_depth/points", self.on_cloud,
                                 qos_profile_sensor_data)
        self.create_subscription(
            VehicleNavigationState,
            "/drone_city_nav/vehicle_state",
            self.on_state,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            NavigationHealth,
            "/drone_city_nav/mppi/navigation_health",
            self.on_health,
            health_qos,
        )

    def on_state(self, msg: VehicleNavigationState) -> None:
        self.state = msg
        self.last_state_wall = time.monotonic()

    def on_health(self, msg: NavigationHealth) -> None:
        self.health = msg

    def on_attitude(self, _msg: VehicleAttitude) -> None:
        self.attitude_count += 1
        self.last_attitude_wall = time.monotonic()

    def on_cloud(self, _msg: PointCloud2) -> None:
        self.cloud_count += 1
        self.last_cloud_wall = time.monotonic()


def tracker_inputs_ready(path: Path) -> tuple[bool, str]:
    try:
        for line in reversed(path.read_text(encoding="utf-8").splitlines()):
            row = json.loads(line)
            if row.get("k") == "alive":
                poses = int(row.get("poses", 0))
                clouds = int(row.get("clouds_buffered", 0))
                age = time.time() - float(row.get("wall", 0.0))
                fresh = 0.0 <= age <= 3.0
                return (poses > 0 and clouds > 0 and fresh,
                        f"tracker_poses={poses} clouds_buffered={clouds} alive_age_s={age:.1f}")
    except (OSError, ValueError, json.JSONDecodeError):
        pass
    return False, "tracker_stats=waiting"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--timeout-s", type=float, default=180.0)
    parser.add_argument("--hold-s", type=float, default=0.0)
    parser.add_argument("--tracker-log", type=Path, required=True)
    args = parser.parse_args()
    if args.timeout_s <= 0 or args.hold_s < 0:
        parser.error("timeout must be positive and hold must not be negative")

    rclpy.init()
    node = ReadinessProbe()
    started = time.monotonic()
    ready_since: float | None = None
    last_report = 0.0
    result = 1
    try:
        while rclpy.ok() and time.monotonic() - started < args.timeout_s:
            rclpy.spin_once(node, timeout_sec=0.1)
            state = node.state
            health = node.health
            if state is not None and (state.armed or state.airborne):
                node.get_logger().error(
                    f"STARTUP_UNSAFE armed={state.armed} airborne={state.airborne} "
                    "before mission-start signal"
                )
                return 2
            if health is not None and health.terminal:
                node.get_logger().error(
                    f"STARTUP_NAV_TERMINAL failure_reason={health.failure_reason}"
                )
                return 3

            tracker_ok, tracker_status = tracker_inputs_ready(args.tracker_log)
            state_ok = state is not None and state.position_valid
            now = time.monotonic()
            # Bootstrap readiness is only true after takeoff and the hover; waiting for
            # that here would deadlock the ground interlock. Require the planner's
            # latched, nonterminal health status; it publishes only when status changes.
            health_ok = health is not None and not health.terminal
            recent_inputs = (
                node.last_attitude_wall is not None
                and now - node.last_attitude_wall <= 2.0
                and node.last_cloud_wall is not None
                and now - node.last_cloud_wall <= 5.0
                and node.last_state_wall is not None
                and now - node.last_state_wall <= 2.0
            )
            ready = (
                recent_inputs
                and state_ok
                and health_ok
                and tracker_ok
            )
            if ready:
                if ready_since is None:
                    ready_since = now
                    node.get_logger().info(
                        f"STARTUP_INPUTS_READY attitude={node.attitude_count} "
                        f"clouds={node.cloud_count} nav_stage={health.stage} "
                        f"{tracker_status}"
                    )
                if now - ready_since >= args.hold_s:
                    node.get_logger().info(
                        f"STARTUP_GATE_PASS ground=true hold_s={args.hold_s:.1f}"
                    )
                    result = 0
                    break
            else:
                ready_since = None
            if now - last_report >= 5.0:
                stage = -1 if health is None else int(health.stage)
                position_valid = False if state is None else state.position_valid
                node.get_logger().info(
                    f"STARTUP_WAIT attitude={node.attitude_count} "
                    f"clouds={node.cloud_count} position_valid={position_valid} "
                    f"nav_stage={stage} {tracker_status}"
                )
                last_report = now
        if result != 0:
            node.get_logger().error(
                f"STARTUP_GATE_TIMEOUT timeout_s={args.timeout_s:.1f}"
            )
        return result
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
