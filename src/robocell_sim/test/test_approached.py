"""Search expiry on the simulated clock before SLAM produces a map."""

import runpy
import secrets
import sys
import time
from collections.abc import Callable

import pytest
import rclpy
from hamcrest import assert_that, equal_to
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from robocell_sim.ros.interfaces.follow_request import String
from robocell_sim.ros.messages import Header, PoseStamped
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool


def observe(receive: Callable[[PoseStamped], None], now: Time) -> None:
    """Deliver an invalid future frame before the real sighting."""
    for stamp in (now.nanoseconds + 10_000_001, now.nanoseconds):
        header = Header(frame_id="odom", stamp=Time(nanoseconds=stamp).to_msg())
        receive(PoseStamped(header=header))


def _replay(node: Node, arrival: int, events: list[tuple[int, str]]) -> None:
    def record(message: String) -> None:
        events.append((clock.now().nanoseconds, message.data))

    clock = node.get_clock()
    executor = SingleThreadedExecutor(context=node.context)
    executor.add_node(node)
    status = node.create_subscription(String, "/follow/search_status", record, 10)
    deadline = time.monotonic() + 2.0
    while not status.get_publisher_count():
        if time.monotonic() >= deadline:
            raise TimeoutError("Search status publisher did not appear")
        executor.spin_once(timeout_sec=0.01)
    receive = {item.topic_name: item.callback for item in node.subscriptions}
    receive["/clock"](Clock(clock=Time(seconds=10).to_msg()))
    receive["/follow/enabled"](Bool(data=True))
    observe(receive["/target/pose"], clock.now())
    for moment in (10_600, 11_000, 12_400, 12_800):
        receive["/clock"](Clock(clock=Time(nanoseconds=moment * 1_000_000).to_msg()))
        if moment == arrival:
            receive["/map"](OccupancyGrid())
        if moment == 11_000:
            deadline = time.monotonic() + 2.0
            while not events and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.01)
            continue
        for _ in range(12):
            executor.spin_once(timeout_sec=0.01)


@pytest.mark.parametrize("arrival", [10_600, 12_400])
def test_search_expires_once_regardless_of_the_first_map(
    arrival: int,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    events: list[tuple[int, str]] = []
    monkeypatch.setenv("ROS_DOMAIN_ID", str(secrets.randbelow(102)))
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "approached.py",
            "--ros-args",
            "-p",
            "use_sim_time:=true",
            "-p",
            "slam:=true",
            "-p",
            "search_timeout:=1.0",
        ],
    )
    monkeypatch.setattr(rclpy, "spin", lambda node: _replay(node, arrival, events))
    runpy.run_module("robocell_sim.approached", run_name="__main__")
    assert_that(
        events,
        equal_to([(11_000_000_000, "search expired")]),
        "Search did not expire exactly once at its simulation deadline",
    )
