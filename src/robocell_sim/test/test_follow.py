"""Follow requests shared by interactive and headless clients."""

import queue
import secrets
from collections.abc import Callable

import pytest
from hamcrest import assert_that, equal_to
from nav2_msgs.action import NavigateToPose
from rclpy.action.client import ActionClient
from rclpy.context import Context
from rclpy.node import Node
from robocell_sim.display.implementations.control.deferred import Deferred
from robocell_sim.ros.implementations.command.follow import follow
from robocell_sim.ros.interfaces.follow_request import String
from robocell_sim.ros.messages import PoseStamped

from test.expiry import expiry
from test.test_navigation import (
    Goal,
    Session,
    _accept,
    _finish,
    _follow,
    _node,
    _pose,
    _tick,
    simulation,
)


@pytest.mark.parametrize("deferred", [True, False])
def test_both_clients_receive_search_and_release_navigation_on_expiry(
    *,
    deferred: bool,
) -> None:
    context = Context()
    context.init(domain_id=secrets.SystemRandom().randint(0, 101))
    node = Node(
        f"follow{secrets.token_hex(4)}",
        context=context,
        cli_args=["--ros-args", "-r", "/follow/enabled:=~/enabled"],
    )
    events = Deferred(queue.SimpleQueue())
    request = follow(
        node,
        ActionClient(node, NavigateToPose, "/navigate_to_pose"),
        lambda: None,
        events.callback if deferred else lambda callback: callback,
    )
    callbacks = {item.topic_name: item.callback for item in node.subscriptions}
    request.toggle()
    pose = PoseStamped()
    pose.header.stamp = node.get_clock().now().to_msg()
    callbacks["/goal_update"](pose)
    callbacks["/target/status"](String(data="lost"))
    callbacks["/follow/search_goal"](pose)
    callbacks["/follow/expired"](expiry(node, pose))
    events.dispatch()
    assert_that(
        (request.status().pursuit.released(), request.status().event),
        equal_to((True, "expired")),
        "expired search did not release the shared Follow session",
    )


def test_follow_ages_observations_on_the_simulation_clock() -> None:
    from rclpy.parameter import Parameter
    from rclpy.time import Time

    context = Context()
    context.init(domain_id=secrets.randbelow(102))
    node = Node(
        f"follow{secrets.token_hex(4)}",
        context=context,
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    clock = node.get_clock()
    clock.set_ros_time_override(Time(seconds=17))
    request = follow(
        node,
        ActionClient(node, NavigateToPose, "/navigate_to_pose"),
        lambda: None,
        lambda callback: callback,
    )
    message = PoseStamped()
    message.header.stamp = clock.now().to_msg()
    receive = {item.topic_name: item.callback for item in node.subscriptions}
    request.toggle()
    receive["/goal_update"](message)
    request.update()
    paused = request.status().pursuit.decision()
    clock.set_ros_time_override(Time(seconds=19))
    request.update()
    receive["/goal_update"](message)
    assert_that(
        (paused, request.status().pursuit.decision()),
        equal_to(("start", "wait")),
        "Follow expired during a pause or accepted an expired observation again",
    )


def withdraw(run: Session, node: Node) -> Goal:
    """Start a new request before the old expiry arrives."""
    _follow(run)
    delayed = expiry(node, _pose(0))
    run[0].stop()
    first = _accept(run)
    _finish(first)
    _tick(run)
    run[0].toggle("follow")
    run[2]["/follow/expired"](delayed)
    _tick(run)
    return first


def expire(run: Session, node: Node) -> Goal:
    """Repeat the expiry and deliver a direct sighting after cancellation."""
    second = _accept(run)
    event = expiry(node, _pose(0))
    run[2]["/follow/expired"](event)
    run[2]["/follow/expired"](event)
    _tick(run)
    _finish(second)
    run[2]["/goal_update"](_pose(7))
    _tick(run)
    return second


@pytest.mark.parametrize("deferred", [False, True])
def test_expiry_cannot_restart_a_cached_follow_request(
    *, deferred: bool
) -> None:
    """Expire the new request after replaying the old request's deadline."""
    node = _node()
    run = simulation(
        (node, Deferred(queue.SimpleQueue())), [], deferred=deferred
    )
    first = withdraw(run, node)
    second = expire(run, node)
    assert_that(
        (
            len(first.cancellations),
            len(second.cancellations),
            run[1].goals,
            run[0].released(),
        ),
        equal_to((1, 1, ["", ""], True)),
        "Stop or expiry did not release its own goal exactly once",
    )


def completion() -> tuple[Session, Callable[[], None]]:
    """Record the dispatched completion of a canceled goal."""
    events: queue.SimpleQueue[Callable[[], None]] = queue.SimpleQueue()
    run = simulation((_node(), Deferred(events)), [], deferred=True)
    _follow(run)
    run[0].stop()
    _finish(_accept(run))
    result = events.get_nowait()
    result()
    return run, result


def test_a_replayed_result_cannot_release_another_follow_goal() -> None:
    """Deliver an old result again after the new goal is accepted."""
    run, result = completion()
    run[0].toggle("follow")
    second = _accept(run)
    result()
    run[0].stop()
    assert_that(
        len(second.cancellations),
        equal_to(1),
        "a late completion did not preserve the new goal for Stop",
    )
