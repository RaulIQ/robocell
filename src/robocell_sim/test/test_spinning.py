"""Tests for processing ROS callbacks independently of panel refreshes."""

import threading
import time

import rclpy
from geometry_msgs.msg import TransformStamped  # type: ignore[import-untyped]
from hamcrest import assert_that, equal_to
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.utilities import try_shutdown
from robocell_sim.robot.implementations.detection.recent import Recent
from robocell_sim.ros.implementations.clock.spinning import Spinning
from robocell_sim.ros.implementations.clock.timed import Timed
from robocell_sim.ros.implementations.command.homed import Homed
from robocell_sim.ros.messages import Buffer, Header, TransformListener
from rosgraph_msgs.msg import Clock  # type: ignore[import-untyped]
from tf2_ros import TransformBroadcaster  # type: ignore[import-untyped]


def nodes(domain: int) -> tuple[Node, Node]:
    """Create a simulated-time panel and a transform source."""
    rclpy.init(domain_id=domain)
    panel = rclpy.create_node(
        "panel_test",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    return panel, rclpy.create_node("transform_source")


def feed(
    source: Node, stopped: threading.Event, slam: threading.Event
) -> threading.Thread:
    """Publish clock and map transforms at two hundred hertz."""
    transforms = TransformBroadcaster(source)
    clocks = source.create_publisher(Clock, "/clock", 100)

    def publish() -> None:
        stamp = 0
        while not stopped.is_set():
            stamp += 5_000_000
            moment = Time(nanoseconds=stamp).to_msg()
            clocks.publish(Clock(clock=moment))
            message = TransformStamped(
                header=Header(stamp=moment, frame_id="map"),
                child_frame_id="odom",
            )
            message.transform.rotation.w = 1.0
            if not slam.is_set():
                transforms.sendTransform(message)
            time.sleep(0.005)

    thread = threading.Thread(target=publish, daemon=True)
    thread.start()
    return thread


def home(panel: Node) -> tuple[Homed, TransformListener]:
    """Create Home with a bounded test freshness window."""
    buffer = Buffer(node=panel)
    return Homed(
        buffer,
        lambda _: None,
        [],
        Recent(Timed(panel), 150_000_000, 50_000_000),
    ), TransformListener(buffer, panel)


def test_slow_polling_rejects_a_live_map_transform() -> None:
    """The old fifty-millisecond spin pattern reproduces the false loss."""
    panel, source = nodes(96)
    stopped = threading.Event()
    thread = feed(source, stopped, stopped)
    home_, _listener = home(panel)
    try:
        deadline = time.monotonic() + 2
        while not home_.available() and time.monotonic() < deadline:
            home_.observe()
            rclpy.spin_once(panel, timeout_sec=0.005)
        if not home_.available():
            raise RuntimeError("TF did not become available during the test")
        checks = []
        for _ in range(12):
            home_.observe()
            checks.append(home_.available())
            rclpy.spin_once(panel, timeout_sec=0)
            time.sleep(0.05)
        assert_that(
            all(checks),
            equal_to(False),
            "slow ROS polling did not reproduce a false SLAM loss",
        )
    finally:
        stopped.set()
        thread.join(timeout=1)
        try_shutdown()


def test_background_spinning_distinguishes_live_and_stopped_slam() -> None:
    """Continuous ROS callbacks keep live Home available and detect a stop."""
    panel, source = nodes(97)
    stopped = threading.Event()
    slam = threading.Event()
    thread = feed(source, stopped, slam)
    home_, _listener = home(panel)
    try:
        with Spinning(panel):
            deadline = time.monotonic() + 2
            while not home_.available() and time.monotonic() < deadline:
                home_.observe()
                time.sleep(0.005)
            if not home_.available():
                raise RuntimeError(
                    "TF did not become available during the test"
                )
            checks = []
            for _ in range(12):
                home_.observe()
                checks.append(home_.available())
                time.sleep(0.05)
            slam.set()
            time.sleep(0.3)
            assert_that(
                (all(checks), home_.available()),
                equal_to((True, False)),
                "background ROS processing did not distinguish "
                "live and stopped TF",
            )
    finally:
        stopped.set()
        thread.join(timeout=1)
        try_shutdown()
