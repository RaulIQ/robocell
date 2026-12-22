"""Follow requests shared by interactive and headless clients."""

import queue
from collections.abc import Callable

import pytest
from hamcrest import assert_that, equal_to
from nav2_msgs.action import NavigateToPose
from rclpy.action.client import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from robocell_sim.display.implementations.control.deferred import Deferred
from robocell_sim.ros.implementations.command.follow import Follow
from robocell_sim.ros.implementations.command.transport import Transport
from robocell_sim.ros.interfaces.follow_request import FollowRequest, String
from robocell_sim.ros.messages import PoseStamped

from test.navigation_session import Goal, Session
from test.test_navigation import (
    accept_goal,
    advance_clock,
    begin_follow,
    created_node,
    expiry,
    finish_goal,
    simulated,
    simulation,
    stamped_pose,
)


def tracking(
    node: Node, *, deferred: bool
) -> tuple[FollowRequest, dict[str, Callable[..., None]], Deferred]:
    """Start an isolated request and its ROS callbacks."""
    events = Deferred(queue.SimpleQueue())
    dispatch = events.callback if deferred else lambda callback: callback
    action = ActionClient(node, NavigateToPose, "/navigate_to_pose")
    request = Follow(node, Transport(action, dispatch))(lambda: None, dispatch)
    callbacks = {item.topic_name: item.callback for item in node.subscriptions}
    request.toggle()
    return request, callbacks, events


def observation(node: Node) -> PoseStamped:
    """Capture a sighting at the node's current time."""
    message = PoseStamped()
    message.header.stamp = node.get_clock().now().to_msg()
    return message


@pytest.mark.parametrize("deferred", [True, False])
def test_both_clients_receive_search_and_release_navigation_on_expiry(
    *,
    deferred: bool,
) -> None:
    """Both clients receive search and release navigation on expiry."""
    node = created_node()
    request, callbacks, events = tracking(node, deferred=deferred)
    pose = observation(node)
    callbacks["/goal_update"](pose)
    callbacks["/target/status"](String(data="lost"))
    callbacks["/follow/search_goal"](pose)
    callbacks["/follow/expired"](expiry(node, pose))
    events.dispatch()
    assert_that(
        (
            request.status().snapshot()[0].status().released(),
            request.status().snapshot()[1],
        ),
        equal_to((True, "expired")),
        "expired search did not release the shared Follow session",
    )


def decision(
    request: FollowRequest,
    receive: dict[str, Callable[..., None]],
    message: PoseStamped,
) -> str:
    """Deliver a fresh observation before advancing the clock."""
    receive["/goal_update"](message)
    request.update()
    return request.status().snapshot()[0].status().decision()


def simulated_node() -> Node:
    """Start an isolated node on the simulation clock."""
    node = created_node()
    node.set_parameters([Parameter("use_sim_time", value=True)])
    simulated(node, 17)
    return node


def test_follow_ages_observations_on_the_simulation_clock() -> None:
    """Follow ages observations on the simulation clock."""
    node = simulated_node()
    request, receive, _ = tracking(node, deferred=False)
    message = observation(node)
    paused = decision(request, receive, message)
    simulated(node, 19)
    request.update()
    receive["/goal_update"](message)
    assert_that(
        (paused, request.status().snapshot()[0].status().decision()),
        equal_to(("start", "wait")),
        "Follow did not respect the original observation deadline",
    )


def withdraw(run: Session, node: Node) -> Goal:
    """Start a new request before the old expiry arrives."""
    begin_follow(run)
    delayed = expiry(node, stamped_pose(0))
    run[0].stop()
    first = accept_goal(run)
    finish_goal(first)
    advance_clock(run)
    run[0].toggle("follow")
    run[2]["/follow/expired"](delayed)
    advance_clock(run)
    return first


def expire(run: Session, node: Node) -> Goal:
    """Repeat the expiry and deliver a direct sighting after cancellation."""
    second = accept_goal(run)
    event = expiry(node, stamped_pose(0))
    run[2]["/follow/expired"](event)
    run[2]["/follow/expired"](event)
    advance_clock(run)
    finish_goal(second)
    run[2]["/goal_update"](stamped_pose(7))
    advance_clock(run)
    return second


@pytest.mark.parametrize("deferred", [False, True])
def test_expiry_cannot_restart_a_cached_follow_request(
    *, deferred: bool
) -> None:
    """Expire the new request after replaying the old request's deadline."""
    node = created_node()
    run = simulation(
        (node, Deferred(queue.SimpleQueue())), [], deferred=deferred
    )
    first = withdraw(run, node)
    second = expire(run, node)
    assert_that(
        (
            len(first[1]),
            len(second[1]),
            run[1].goals(),
            run[0].status().released(),
        ),
        equal_to((1, 1, ["", ""], True)),
        "Stop or expiry did not release its own goal exactly once",
    )


def completion() -> tuple[Session, Callable[[], None]]:
    """Record the dispatched completion of a canceled goal."""
    events: queue.SimpleQueue[Callable[[], None]] = queue.SimpleQueue()
    run = simulation((created_node(), Deferred(events)), [], deferred=True)
    begin_follow(run)
    run[0].stop()
    finish_goal(accept_goal(run))
    result = events.get_nowait()
    result()
    return run, result


def test_a_replayed_result_cannot_release_another_follow_goal() -> None:
    """Deliver an old result again after the new goal is accepted."""
    run, result = completion()
    run[0].toggle("follow")
    second = accept_goal(run)
    result()
    run[0].stop()
    assert_that(
        len(second[1]),
        equal_to(1),
        "a late completion did not preserve the new goal for Stop",
    )
