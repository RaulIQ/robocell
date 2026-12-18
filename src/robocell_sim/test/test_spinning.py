"""Tests for processing ROS callbacks independently of panel refreshes."""

import threading
import time
from collections.abc import Callable, Generator
from concurrent.futures import Future
from contextlib import ExitStack, contextmanager
from functools import partial
from itertools import count

import rclpy
from hamcrest import assert_that, equal_to
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.publisher import Publisher
from rclpy.time import Time
from rclpy.utilities import try_shutdown
from robocell_sim.robot.implementations.detection.recent import Recent
from robocell_sim.ros.implementations.clock.spinning import Spinning
from robocell_sim.ros.implementations.clock.timed import Timed
from robocell_sim.ros.implementations.command.homed import Homed
from robocell_sim.ros.messages import Buffer, TransformListener
from rosgraph_msgs.msg import Clock
from tf2_ros import TransformBroadcaster  # type: ignore[import-untyped]

from test.test_homed import mapped


def nodes(domain: int) -> tuple[Node, Node]:
    """Create a simulated-time panel and a transform source."""
    rclpy.init(domain_id=domain)
    panel = rclpy.create_node(
        "panel_test",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    return panel, rclpy.create_node("transform_source")


def publish(
    clocks: Publisher,
    transforms: TransformBroadcaster,
    stopped: threading.Event,
    slam: threading.Event,
) -> None:
    """Broadcast independent clock and map updates at two hundred hertz."""
    for stamp in count(5_000_000, 5_000_000):
        if stopped.is_set():
            break
        moment = Time(nanoseconds=stamp).to_msg()
        clocks.publish(Clock(clock=moment))
        if not slam.is_set():
            transforms.sendTransform(mapped(stamp))
        time.sleep(0.005)


@contextmanager
def feed(source: Node) -> Generator[threading.Event]:
    """Stop only the map stream until the clock is released."""
    stopped, slam = threading.Event(), threading.Event()
    thread = threading.Thread(
        target=publish,
        args=(
            source.create_publisher(Clock, "/clock", 100),
            TransformBroadcaster(source),
            stopped,
            slam,
        ),
        daemon=True,
    )
    thread.start()
    try:
        yield slam
    finally:
        stopped.set()
        thread.join(timeout=1)


def home(panel: Node) -> tuple[Homed, TransformListener]:
    """Create Home with a bounded test freshness window."""
    buffer = Buffer(node=panel)
    return Homed(
        buffer,
        lambda _: None,
        Future(),
        Recent(Timed(panel), 150_000_000, 50_000_000),
    ), TransformListener(buffer, panel)


def synchronize(target: Homed, poll: Callable[[], None]) -> None:
    """Wait for the first usable map transform."""
    deadline = time.monotonic() + 2
    while not target.available() and time.monotonic() < deadline:
        target.observe()
        poll()
    if not target.available():
        message = "TF did not become available during the test"
        raise RuntimeError(message)


def monitor(target: Homed, poll: Callable[[], None]) -> bool:
    """Sample every refresh even when the transform becomes stale."""
    checks = []
    for _ in range(12):
        target.observe()
        checks.append(target.available())
        poll()
        time.sleep(0.05)
    return all(checks)


def test_slow_polling_rejects_a_live_map_transform() -> None:
    """The old fifty-millisecond spin pattern reproduces the false loss."""
    panel, source = nodes(96)
    target, _listener = home(panel)
    with ExitStack() as resources:
        resources.callback(try_shutdown)
        resources.enter_context(feed(source))
        synchronize(target, partial(rclpy.spin_once, panel, timeout_sec=0.005))
        live = monitor(target, partial(rclpy.spin_once, panel, timeout_sec=0))
    assert_that(
        live,
        equal_to(obj=False),
        "slow ROS polling did not reproduce a false SLAM loss",
    )


def test_background_spinning_distinguishes_live_and_stopped_slam() -> None:
    """Continuous callbacks distinguish live and stopped SLAM."""
    panel, source = nodes(97)
    target, _listener = home(panel)
    with Spinning(panel)(), feed(source) as slam:
        synchronize(target, partial(time.sleep, 0.005))
        live = monitor(target, lambda: None)
        slam.set()
        time.sleep(0.3)
        stopped = target.available()
    assert_that(
        (live, stopped),
        equal_to((True, False)),
        "background callbacks did not distinguish live and stopped TF",
    )
