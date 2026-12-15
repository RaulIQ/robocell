"""Time the #205 window with lightweight subscriptions only."""

import json
import os
import sys
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import qos_profile_sensor_data

from docs.following.profile import cpu


def run(output: Path) -> None:
    rclpy.init()
    node = rclpy.create_node("stationary")
    maps, poses = [], []
    node.create_subscription(OccupancyGrid, "/map", lambda msg: maps.append(msg.info.width), 1)
    node.create_subscription(
        Odometry, "/visual/odometry", lambda msg: poses.append(msg.header.stamp),
        qos_profile_sensor_data,
    )
    deadline = time.monotonic() + 90
    while not (poses and any(maps)):
        if time.monotonic() >= deadline:
            raise TimeoutError("Stationary camera failed to start")
        rclpy.spin_once(node, timeout_sec=0.1)
    warm = time.monotonic() + 8
    while time.monotonic() < warm:
        rclpy.spin_once(node, timeout_sec=0.1)
    first = cpu()
    lower = time.time_ns()
    while time.time_ns() - lower < 40_000_000_000:
        rclpy.spin_once(node, timeout_sec=0.05)
    upper = time.time_ns()
    last = cpu()
    wall = (upper - lower) / 1e9
    result = {"lower": lower, "upper": upper, "total": (last.container - first.container) / 1e6 / wall}
    for key in first.processes.keys() & last.processes.keys():
        if key[1] in ("main.py", "component_conta", "transfer"):
            result[key[1]] = (last.processes[key] - first.processes[key]) / os.sysconf("SC_CLK_TCK") / wall
    (output / "window.json").write_text(json.dumps(result))
    time.sleep(1)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    run(Path(sys.argv[1]))
