"""Drive the compiled depth scan relay with a controlled ROS clock and TF."""

import os
import secrets
import signal
import time
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Protocol, final, override

import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from hamcrest import assert_that, equal_to
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

if TYPE_CHECKING:
    from collections.abc import Callable


class _Depth(Protocol):
    """Drive the input streams of a depth relay."""

    def wait(self, duration: float) -> None: ...
    def advance(self, ms: int) -> None: ...
    def scan(self, ms: int, frame: str = "camera") -> None: ...
    def transform(self, ms: int, frame: str = "camera") -> None: ...
    def connect(self, readings: list[int]) -> None: ...


@final
@dataclass(frozen=True)
class Stream(_Depth):
    """Publish depth frames, transforms and simulation time independently."""

    _node: Node
    _clocks: Publisher
    _frames: Publisher
    _transforms: Publisher

    @override
    def wait(self, duration: float) -> None:
        """Service callbacks for a bounded wall interval."""
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(self._node, timeout_sec=0.01)

    @override
    def advance(self, ms: int) -> None:
        """Set simulated time in milliseconds."""
        clock = Clock(clock=Time(nanoseconds=ms * 1_000_000).to_msg())
        for _ in range(6):
            self._clocks.publish(clock)
            self.wait(0.01)

    @override
    def scan(self, ms: int, frame: str = "camera") -> None:
        """Send a depth scan stamped at capture."""
        scan = LaserScan(
            angle_increment=0.1,
            angle_max=0.1,
            range_min=0.3,
            range_max=3.0,
            ranges=[1.0, 1.5],
        )
        scan.header.frame_id = frame
        scan.header.stamp = Time(nanoseconds=ms * 1_000_000).to_msg()
        self._frames.publish(scan)

    @override
    def transform(self, ms: int, frame: str = "camera") -> None:
        """Supply the camera pose at the specified time."""
        pose = TransformStamped(child_frame_id=frame)
        pose.header.frame_id = "odom"
        pose.header.stamp = Time(nanoseconds=ms * 1_000_000).to_msg()
        pose.transform.rotation.w = 1.0
        self._transforms.publish(TFMessage(transforms=[pose]))

    @override
    def connect(self, readings: list[int]) -> None:
        """Confirm end-to-end delivery without priming the camera TF history."""
        for stamp in range(5_000, 5_025):
            self.advance(10_000)
            self.transform(stamp, "probe")
            self.scan(stamp, "probe")
            self.wait(0.06)
            if readings:
                self.advance(10_000)
                readings.clear()
                return
        message = "The scan relay did not forward a probe frame"
        raise TimeoutError(message)


def channel(node: Node, received: list[int]) -> Stream:
    """Record relayed timestamps while publishing independent inputs."""

    def record(scan: LaserScan) -> None:
        received.append(Time.from_msg(scan.header.stamp).nanoseconds)

    node.create_subscription(LaserScan, "/scan/slam", record, 10)
    return Stream(
        node,
        node.create_publisher(Clock, "/clock", 10),
        node.create_publisher(LaserScan, "/scan/depth", 10),
        node.create_publisher(TFMessage, "/tf", 10),
    )


def launch(domain: int) -> int:
    """Start the compiled relay on the probe's ROS domain."""
    executable = os.environ.get(
        "SLAM_SCAN",
        str(
            Path(__file__).resolve().parents[3]
            / "build/robocell_scan/slam_scan"
        ),
    )
    return os.posix_spawn(
        executable,
        [
            executable,
            "--ros-args",
            "--log-level",
            "fatal",
            "-p",
            "use_sim_time:=true",
            "-p",
            "transform_timeout:=0.6",
        ],
        {**os.environ, "ROS_DOMAIN_ID": str(domain)},
    )


@pytest.fixture
def transport() -> Iterator[Node]:
    """Isolate the relay and probe on a shared ROS domain."""
    rclpy.init(domain_id=secrets.randbelow(102))
    node = rclpy.create_node(f"probe{secrets.token_hex(4)}")
    try:
        yield node
    finally:
        destroy: Callable[[], None] = node.destroy_node
        destroy()
        rclpy.shutdown()


def exited(process: int, duration: float) -> bool:
    """Reap the relay within a bounded interval."""
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        if os.waitpid(process, os.WNOHANG)[0]:
            return True
        time.sleep(0.01)
    return False


def stop(process: int) -> None:
    """Interrupt the relay and kill it if graceful shutdown stalls."""
    os.kill(process, signal.SIGINT)
    if not exited(process, 3):
        os.kill(process, signal.SIGKILL)
        message = f"Relay {process} did not stop after SIGINT"
        if not exited(process, 1):
            message = f"Relay {process} did not exit after SIGKILL"
        raise TimeoutError(message)


@pytest.fixture
def relay(transport: Node) -> Iterator[tuple[Stream, list[int]]]:
    """Start the compiled relay for one timing sequence."""
    readings: list[int] = []
    stream = channel(transport, readings)
    process = launch(transport.context.get_domain_id())
    try:
        stream.connect(readings)
        yield stream, readings
    finally:
        stop(process)


@pytest.mark.parametrize("step", [0, 40], ids=["pause", "slow"])
def test_wall_time_cannot_expire_a_fresh_scan(
    relay: tuple[Stream, list[int]],
    step: int,
) -> None:
    """Advance wall time beyond the timeout while ROS time stays within it."""
    stream, readings = relay
    stream.scan(10_000)
    for tick in range(1, 5):
        stream.advance(10_000 + tick * step)
        stream.wait(0.12)
    stream.advance(10_200)
    stream.transform(10_000)
    stream.wait(0.15)
    assert_that(
        readings,
        equal_to([10_000_000_000]),
        "a fresh frame did not survive a simulation pause",
    )


def test_a_missing_transform_cannot_block_a_newer_scan(
    relay: tuple[Stream, list[int]],
) -> None:
    """The first frame predates TF history and a later frame has a pose."""
    stream, readings = relay
    stream.scan(9_800)
    stream.transform(10_000)
    stream.scan(10_000)
    stream.wait(0.2)
    stream.transform(9_800)
    stream.wait(0.12)
    assert_that(
        readings,
        equal_to([10_000_000_000]),
        "the relay did not discard only the unusable scan",
    )


def test_a_transform_after_the_deadline_cannot_revive_a_scan(
    relay: tuple[Stream, list[int]],
) -> None:
    """Advance simulation time beyond the timeout before supplying TF."""
    stream, readings = relay
    stream.scan(10_000)
    stream.wait(0.08)
    stream.advance(10_701)
    stream.transform(10_000)
    stream.transform(10_701)
    stream.scan(10_701)
    stream.wait(0.2)
    assert_that(
        readings,
        equal_to([10_701_000_000]),
        "the relay did not discard the expired scan",
    )


def delayed(stream: Stream, ms: int) -> None:
    """Deliver a delayed image while only a past pose is available."""
    stream.transform(9_990)
    stream.advance(10_000 + ms)
    stream.scan(10_000)
    stream.wait(0.08)


@pytest.mark.parametrize("delay", [50, 100, 200, 500])
def test_sensor_latency_does_not_consume_the_transform_deadline(
    relay: tuple[Stream, list[int]],
    delay: int,
) -> None:
    """Delay acquisition delivery and the later TF independently."""
    stream, readings = relay
    delayed(stream, delay)
    stream.advance(10_000 + delay * 2)
    early = list(readings)
    stream.transform(10_010)
    stream.wait(0.15)
    assert_that(
        (early, readings),
        equal_to(([], [10_000_000_000])),
        "the relay did not wait for a valid camera pose",
    )


def test_late_scans_cannot_rewind_published_time(
    relay: tuple[Stream, list[int]],
) -> None:
    """Delay an earlier depth sample until the newer one reached Nav2."""
    stream, readings = relay
    stream.transform(9_900)
    stream.transform(10_000)
    stream.scan(10_000)
    stream.wait(0.16)
    stream.scan(10_000)
    stream.scan(9_900)
    stream.wait(0.16)
    assert_that(
        readings,
        equal_to([10_000_000_000]),
        "navigation time did not advance monotonically",
    )


def test_a_clock_reset_discards_only_the_previous_run(
    relay: tuple[Stream, list[int]],
) -> None:
    """A new simulation can start with earlier timestamps."""
    stream, readings = relay
    stream.scan(10_000)
    stream.wait(0.08)
    stream.advance(1_000)
    stream.transform(1_000)
    stream.scan(1_000)
    stream.transform(10_000)
    stream.wait(0.18)
    assert_that(
        readings,
        equal_to([1_000_000_000]),
        "the relay did not clear the old clock epoch",
    )


def test_a_ready_older_scan_preserves_a_newer_pending_frame(
    relay: tuple[Stream, list[int]],
) -> None:
    """A frame received first may need a later pose than its successor."""
    stream, readings = relay
    stream.transform(9_900)
    stream.scan(10_000)
    stream.scan(9_900)
    stream.wait(0.16)
    stream.transform(10_000)
    stream.wait(0.16)
    assert_that(
        readings,
        equal_to([9_900_000_000, 10_000_000_000]),
        "the newer pending frame did not survive the late one",
    )
