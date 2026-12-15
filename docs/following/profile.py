"""Record the production control loop during a bounded follow scenario."""

import csv
import os
import time
from collections.abc import Iterable
from dataclasses import astuple, dataclass
from functools import partial
from pathlib import Path
from typing import final

from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, TimeReference
from std_msgs.msg import String

from docs.following.control import Event, measure


def rgb(message: TimeReference) -> Event:
    """Keep the original publication time when a camera stamp is relayed."""
    stamp = message.header.stamp
    wall = message.time_ref
    return Event(
        "rgb", wall.sec * 10**9 + wall.nanosec, stamp.sec * 10**9 + stamp.nanosec
    )


def local(
    events: list[Event], trace: Iterable[str], sources: Iterable[tuple[int, int]] = ()
) -> list[Event]:
    """Prefer the original DDS source clock when a local relay forwards RGB."""
    times = dict(sources)
    for line in trace:
        if line.startswith("rgb_callback "):
            _, stamp, _, source, _ = line.split()
            times[int(stamp)] = int(source)
        elif line.startswith("rgb_intra "):
            _, stamp, wall, *_ = line.split()
            times.setdefault(int(stamp), int(wall))
    return [
        Event("rgb", times[event.stamp], event.stamp)
        if event.name == "rgb" and event.stamp in times else event
        for event in events
    ]


def busy(line: str) -> int:
    """Read host work ticks without idle, I/O wait or double-counted guest time."""
    user, nice, system, _, _, irq, softirq, steal = map(int, line.split()[1:9])
    return user + nice + system + irq + softirq + steal


@final
@dataclass(frozen=True)
class Usage:
    """Linux counters for the host, container and persistent processes."""

    host: int
    container: int
    processes: dict[tuple[int, str], int]


def cpu() -> Usage:
    """Collect Linux user and system ticks for processes visible in the container."""
    ticks = {}
    for entry in Path("/proc").glob("[0-9]*/stat"):
        try:
            name, values = entry.read_text().rsplit(")", 1)
            fields = values.split()
            ticks[int(entry.parent.name), name.split("(", 1)[1]] = sum(
                map(int, fields[11:13])
            )
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
    with Path("/proc/stat").open() as stream:
        host = busy(stream.readline())
    counters = dict(
        line.split()
        for line in Path("/sys/fs/cgroup/cpu.stat").read_text().splitlines()
    )
    return Usage(host, int(counters["usage_usec"]), ticks)


@final
class Profile:
    """Capture source timestamps and resource usage during a scenario."""

    def __init__(self, node: Node) -> None:
        self.events: list[Event] = []
        self.sources: dict[int, int] = {}
        self.samples: list[tuple[int, int, Usage]] = []
        node.create_subscription(TimeReference, "/profile/source", self.source, 20)
        node.create_subscription(TimeReference, "/profile/rgb", self.received, 20)
        node.create_subscription(CameraInfo, "/camera/camera_info", self.frame, 10)
        for name, topic in (
            ("camera", "/profile/camera"),
            ("pose", "/target/pose"),
            ("score", "/profile/score"),
        ):
            node.create_subscription(PoseStamped, topic, partial(self.pose, name), 20)
        for name, topic in (("nav", "/cmd_vel_nav"), ("cmd", "/cmd_vel")):
            node.create_subscription(Twist, topic, partial(self.velocity, name), 20)
        node.create_subscription(String, "/target/status", self.status, 10)

    def source(self, message: TimeReference) -> None:
        event = rgb(message)
        self.sources[event.stamp] = event.wall

    def received(self, message: TimeReference, info: dict[str, int]) -> None:
        source = rgb(message)
        self.events.append(source)
        self.events.append(Event("received", info["source_timestamp"], source.stamp))

    def frame(self, message: CameraInfo, info: dict[str, int]) -> None:
        stamp = message.header.stamp
        self.events.append(
            Event("frame", info["source_timestamp"], stamp.sec * 10**9 + stamp.nanosec)
        )

    def pose(self, name: str, message: PoseStamped, info: dict[str, int]) -> None:
        stamp = message.header.stamp
        position = message.pose.position
        self.events.append(
            Event(
                name,
                info["source_timestamp"],
                stamp.sec * 10**9 + stamp.nanosec,
                position.x,
                position.z,
            )
        )

    def velocity(self, name: str, message: Twist, info: dict[str, int]) -> None:
        self.events.append(
            Event(
                name, info["source_timestamp"], x=message.linear.x, z=message.angular.z
            )
        )

    def status(self, message: String, info: dict[str, int]) -> None:
        if message.data in {"lost", "stale", "invalid_depth", "tf_unavailable"}:
            self.events.append(Event("loss", info["source_timestamp"]))

    def sample(self) -> None:
        self.samples.append((time.time_ns(), time.monotonic_ns(), cpu()))

    def report(self, output: Path, duration: float) -> dict[str, float]:
        (lower, start, first), (upper, stop, last) = self.samples
        before, after = first.processes, last.processes
        elapsed = (stop - start) / 1e9
        records = self.events
        if trace := os.environ.get("ROBOCELL_RGB_TRACE"):
            with Path(trace).open() as stream:
                records = local(records, stream, self.sources.items())
        elif self.sources:
            records = local(records, (), self.sources.items())
        events = sorted(
            (event for event in records if lower <= event.wall < upper),
            key=lambda event: event.wall,
        )
        with (output / "control.csv").open("w") as stream:
            writer = csv.writer(stream)
            writer.writerow(("event", "source_ns", "stamp_ns", "x", "z"))
            writer.writerows(map(astuple, events))
        with (output / "cpu.csv").open("w") as stream:
            writer = csv.writer(stream)
            writer.writerow(("pid", "process", "start_ticks", "stop_ticks", "cpu_pct"))
            for key in sorted(before.keys() & after.keys()):
                percent = (
                    100
                    * (after[key] - before[key])
                    / os.sysconf("SC_CLK_TCK")
                    / elapsed
                )
                writer.writerow((*key, before[key], after[key], percent))
        return {
            **measure(events),
            "wall_s": elapsed,
            "real_time_factor": duration / elapsed,
            "host_cpu_pct": 100
            * (last.host - first.host)
            / os.sysconf("SC_CLK_TCK")
            / elapsed,
            "container_cpu_pct": 100
            * (last.container - first.container)
            / 1e6
            / elapsed,
        }
