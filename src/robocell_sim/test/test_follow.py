"""Follow requests shared by interactive and headless clients."""

import queue
import secrets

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
