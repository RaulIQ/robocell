"""Measure publisher-to-publisher latency in an isolated cube/depth launch."""

import argparse
import json
import os
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def cpu() -> tuple[dict[int, int], float]:
    """Read per-process CPU ticks and container CPU seconds."""
    workers = {}
    for entry in Path("/proc").glob("[0-9]*/exe"):
        try:
            if entry.readlink().name in {
                "rgbd_sync",
                "rgbd_odometry",
                "rtabmap",
                "component_container_mt",
            }:
                fields = entry.with_name("stat").read_text().rsplit(")", 1)[1].split()
                workers[int(entry.parent.name)] = sum(map(int, fields[11:13]))
        except (FileNotFoundError, PermissionError):
            continue
    counters = dict(
        line.split()
        for line in Path("/sys/fs/cgroup/cpu.stat").read_text().splitlines()
    )
    return workers, int(counters["usage_usec"]) / 1e6


def record(node: Node, seconds: float, workers: int) -> dict[str, float]:
    """Match camera and odometry samples by their simulation header time."""
    frames: dict[tuple[int, int], int] = {}
    poses: dict[tuple[int, int], int] = {}
    maps: list[int] = []

    def frame(message: Image, info: dict[str, int]) -> None:
        stamp = message.header.stamp
        frames[stamp.sec, stamp.nanosec] = info["source_timestamp"]

    def pose(message: Odometry, info: dict[str, int]) -> None:
        stamp = message.header.stamp
        poses[stamp.sec, stamp.nanosec] = info["source_timestamp"]

    node.create_subscription(Image, "/camera/image_raw", frame, qos_profile_sensor_data)
    node.create_subscription(
        Odometry, "/visual/odometry", pose, qos_profile_sensor_data
    )
    node.create_subscription(
        OccupancyGrid, "/map", lambda msg: maps.append(msg.info.width), 1
    )
    deadline = time.monotonic() + 90
    while not (poses and any(maps)):
        if time.monotonic() >= deadline:
            raise TimeoutError(
                f"Pipeline startup timed out with {len(frames)} frames, {len(poses)} poses and {len(maps)} maps"
            )
        rclpy.spin_once(node, timeout_sec=0.1)
    warm = time.monotonic() + 8
    while time.monotonic() < warm:
        rclpy.spin_once(node, timeout_sec=0.1)
    before, total = cpu()
    if len(before) != workers:
        raise RuntimeError(
            f"Expected {workers} RTAB-Map processes and found {len(before)}"
        )
    start = time.monotonic()
    lower = time.time_ns()
    while time.monotonic() - start < seconds:
        rclpy.spin_once(node, timeout_sec=0.05)
    upper = time.time_ns()
    elapsed = time.monotonic() - start
    after, end = cpu()
    if before.keys() != after.keys():
        raise RuntimeError("RTAB-Map processes changed during the sample")
    drain = time.monotonic() + 1
    while time.monotonic() < drain:
        rclpy.spin_once(node, timeout_sec=0.05)
    window = {stamp: value for stamp, value in poses.items() if lower <= value < upper}
    delays = [
        (value - frames[stamp]) / 1e6
        for stamp, value in window.items()
        if stamp in frames
    ]
    if not delays or min(delays) < 0 or len(delays) < 0.95 * len(window):
        raise ValueError(
            f"Invalid frame timestamps or pairing coverage ({len(delays)} of {len(window)})"
        )
    ticks = sum(after.values()) - sum(before.values())
    return {
        "wall_s": elapsed,
        "workers_cpu_pct": 100 * ticks / os.sysconf("SC_CLK_TCK") / elapsed,
        "container_cpu_pct": 100 * (end - total) / elapsed,
        "frames": sum(lower <= value < upper for value in frames.values()),
        "poses": len(window),
        "pairs": len(delays),
        "median_ms": float(np.median(delays)),
        "p95_ms": float(np.percentile(delays, 95)),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, choices=(1, 3), required=True)
    parser.add_argument("--seconds", type=float, default=40)
    args = parser.parse_args()
    if not 0 < args.seconds < float("inf"):
        parser.error("The measurement window must be finite and positive")
    rclpy.init()
    node = rclpy.create_node("transport_benchmark")
    try:
        print(json.dumps(record(node, args.seconds, args.workers)))
    finally:
        node.destroy_node()
        rclpy.shutdown()
