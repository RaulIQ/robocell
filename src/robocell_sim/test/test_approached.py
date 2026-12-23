"""Search expiry on the simulated clock before SLAM produces a map."""

import runpy
import secrets
import sys
import time
from collections.abc import Callable

import pytest
import rclpy
from hamcrest import assert_that, equal_to
from rclpy.clock import Clock as Simulation
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from robocell_sim.ros.interfaces.follow_request import String
from robocell_sim.ros.messages import (
    Clock,
    GoalInfo,
    Header,
    OccupancyGrid,
    PoseStamped,
)


def observe(receive: Callable[[PoseStamped], None], now: Time) -> None:
    """Deliver an invalid future frame before the real sighting."""
    for stamp in (now.nanoseconds + 10_000_001, now.nanoseconds):
        header = Header(frame_id="odom", stamp=Time(nanoseconds=stamp).to_msg())
        receive(PoseStamped(header=header))


def replay(
    node: Node,
    timing: tuple[int, int],
    results: tuple[list[tuple[int, str]], list[GoalInfo]],
    request: GoalInfo,
) -> None:
    """Deliver map and camera events on the simulated clock."""
    executor = listening(node, results)
    receive = {item.topic_name: item.callback for item in node.subscriptions}
    arrival, start = timing
    for moment in sorted(
        {10_000, 11_234, start, 10_600, 11_000, 12_400, 12_800}
    ):
        stamp = Time(nanoseconds=moment * 1_000_000).to_msg()
        receive["/clock"](Clock(clock=stamp))
        deliver(receive, (moment, start), request, node.get_clock())
        if moment == arrival:
            receive["/map"](OccupancyGrid())
        for _ in range(12):
            executor.spin_once(timeout_sec=0.01)


def previous() -> GoalInfo:
    """Simulate a distinct request before the missed Stop."""
    request = GoalInfo()
    request.goal_id.uuid = list(secrets.token_bytes(16))
    return request


def deliver(
    receive: dict[str, Callable[..., None]],
    timing: tuple[int, int],
    request: GoalInfo,
    clock: Simulation,
) -> None:
    """Replay the missed stop and both camera events."""
    moment, start = timing
    sightings = (10_000, 11_234)
    late = 11_000
    if moment == sightings[0] and start == late:
        receive["/follow/enabled"](previous())
    if moment == start:
        receive["/follow/enabled"](request)
    if moment in sightings:
        observe(receive["/target/pose"], clock.now())


def listening(
    node: Node, results: tuple[list[tuple[int, str]], list[GoalInfo]]
) -> SingleThreadedExecutor:
    """Wait for both search topics before replay."""
    events, expiries = results

    def record(message: String) -> None:
        events.append((clock.now().nanoseconds, message.data))

    clock = node.get_clock()
    executor = SingleThreadedExecutor(context=node.context)
    executor.add_node(node)
    status = node.create_subscription(
        String, "/follow/search_status", record, 10
    )
    expired = node.create_subscription(
        GoalInfo, "/follow/expired", expiries.append, 10
    )
    wait(executor, status.get_publisher_count, expired.get_publisher_count)
    return executor


def wait(
    executor: SingleThreadedExecutor,
    status: Callable[[], int],
    expired: Callable[[], int],
) -> None:
    """Wait for both publishers."""
    deadline = time.monotonic() + 2.0
    while not (status() and expired()):
        if time.monotonic() >= deadline:
            error = "Search status publisher did not appear"
            raise TimeoutError(error)
        executor.spin_once(timeout_sec=0.01)


@pytest.mark.parametrize("predictive", ["true", "false"])
@pytest.mark.parametrize("arrival", [10_600, 12_400])
@pytest.mark.parametrize("start", [9_937, 10_183, 10_573, 11_000])
def test_search_expires_once_regardless_of_the_first_map(
    predictive: str,
    arrival: int,
    start: int,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Check callback order and a frame after expiry."""
    events: list[tuple[int, str]] = []
    expiries: list[GoalInfo] = []
    request = GoalInfo(stamp=Time(seconds=9, nanoseconds=550_000_001).to_msg())
    request.goal_id.uuid = list(secrets.token_bytes(16))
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
            "-p",
            f"predictive:={predictive}",
        ],
    )
    monkeypatch.setattr(
        rclpy,
        "spin",
        lambda node: replay(
            node, (arrival, start), (events, expiries), request
        ),
    )
    runpy.run_module("robocell_sim.approached", run_name="__main__")
    assert_that(
        (events, expiries),
        equal_to(
            (
                [(11_000_000_000, "search expired")],
                [
                    GoalInfo(
                        goal_id=request.goal_id,
                        stamp=Time(seconds=10).to_msg(),
                    )
                ],
            )
        ),
        "Search did not expire exactly once at its simulation deadline",
    )
