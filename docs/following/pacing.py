"""Measure delivery gaps and resource use while following the cube."""

import csv
import time
from pathlib import Path
from typing import final

import numpy as np
from action_msgs.msg import GoalStatusArray
from builtin_interfaces.msg import Time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from rtabmap_msgs.msg import OdomInfo
from sensor_msgs.msg import CameraInfo


@final
class Pacing:
    """Observe the clock, rendered RGB-D pairs and accepted controller goals."""

    def __init__(self, node: Node) -> None:
        self.samples: list[tuple[str, float, float]] = []
        self.goals: set[bytes] = set()
        self.loads: list[tuple[float, float, float, float | None]] = []
        self.gpu = next(
            Path("/sys/class/drm").glob("card*/device/gpu_busy_percent"), None
        )
        node.create_subscription(
            OdomInfo, "/odom_info", self.tracking, qos_profile_sensor_data
        )
        node.create_subscription(Clock, "/clock", self.clock, 1)
        self.color = (0, 0)
        self.depth = (0, 0)
        node.create_subscription(CameraInfo, "/camera/camera_info", self.frame, 1)
        node.create_subscription(CameraInfo, "/camera/depth/camera_info", self.range, 1)
        node.create_subscription(
            GoalStatusArray, "/follow_path/_action/status", self.actions, 10
        )

    def record(self, name: str, stamp: Time) -> None:
        self.samples.append((name, stamp.sec + stamp.nanosec / 1e9, time.monotonic()))

    def frame(self, message: CameraInfo) -> None:
        self.color = (message.width, message.height)
        self.record("frame", message.header.stamp)

    def range(self, message: CameraInfo) -> None:
        self.depth = (message.width, message.height)

    def clock(self, message: Clock) -> None:
        self.record("clock", message.clock)
        _, sim, wall = self.samples[-1]
        if self.loads and wall - self.loads[-1][1] < 1:
            return
        try:
            counters = dict(
                line.split() for line in Path("/sys/fs/cgroup/cpu.stat").read_text().splitlines()
            )
            cpu = float(counters["usage_usec"]) / 1e6
        except (OSError, KeyError, ValueError):
            cpu = float("nan")
        try:
            gpu = float(self.gpu.read_text()) if self.gpu else None
        except (OSError, ValueError):
            gpu = None
        self.loads.append((sim, wall, cpu, gpu))

    def tracking(self, message: OdomInfo) -> None:
        self.record("lost" if message.lost else "tracked", message.header.stamp)

    def actions(self, message: GoalStatusArray) -> None:
        for status in message.status_list:
            key = bytes(status.goal_info.goal_id.uuid)
            if key not in self.goals:
                self.goals.add(key)
                self.record("goal", status.goal_info.stamp)

    def report(self, output: Path, start: float) -> dict[str, float]:
        metrics: dict[str, float] = {
            "rgb_width": self.color[0], "rgb_height": self.color[1],
            "depth_width": self.depth[0], "depth_height": self.depth[1],
        }
        with (output / "pacing.csv").open("w") as stream:
            writer = csv.writer(stream)
            writer.writerow(("event", "simulation_s", "monotonic_s"))
            writer.writerows((name, sim - start, wall) for name, sim, wall in self.samples)
        for phase, lo, hi in (
            ("run", 0, 26), ("idle", 2, 8), ("moving", 8, 16), ("settled", 20, 26)
        ):
            loads = [row for row in self.loads if lo <= row[0] - start < hi]
            if len(loads) > 1 and np.isfinite(loads[-1][2] - loads[0][2]):
                metrics[f"{phase}_cpu_cores"] = (
                    (loads[-1][2] - loads[0][2]) / (loads[-1][1] - loads[0][1])
                )
            busy = [row[3] for row in loads if row[3] is not None]
            if busy:
                metrics[f"{phase}_gpu_busy_pct"] = sum(busy) / len(busy)
            tracking = [
                name for name, sim, _ in self.samples
                if name in ("lost", "tracked") and lo <= sim - start < hi
            ]
            if tracking:
                metrics[f"{phase}_tracking_pct"] = (
                    100 * tracking.count("tracked") / len(tracking)
                )
            metrics[f"{phase}_goals"] = sum(
                name == "goal" and lo <= sim - start < hi for name, sim, _ in self.samples
            )
            for event in ("clock", "frame"):
                deliveries = [(s, w) for name, s, w in self.samples if name == event]
                gaps = [
                    (wall - previous) * 1000
                    for (_, previous), (sim, wall) in zip(deliveries, deliveries[1:])
                    if lo <= sim - start < hi
                ]
                if gaps:
                    metrics[f"{phase}_{event}_p99_ms"] = float(np.percentile(gaps, 99))
                    metrics[f"{phase}_{event}_max_ms"] = max(gaps)
        return metrics
