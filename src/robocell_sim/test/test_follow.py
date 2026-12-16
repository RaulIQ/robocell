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

from test.labels import View


@pytest.mark.parametrize("deferred", [True, False])
def test_both_clients_receive_search_and_release_navigation_on_expiry(
    *, deferred: bool,
) -> None:
    context = Context()
    context.init(domain_id=secrets.SystemRandom().randint(0, 101))
    node = Node(f"follow{secrets.token_hex(4)}", context=context)
    events = Deferred(queue.SimpleQueue())
    view = View([])
    request = follow(
        node,
        ActionClient(node, NavigateToPose, "/navigate_to_pose"),
        view,
        lambda: None,
        events.callback if deferred else lambda callback: callback,
    )
    callbacks = {item.topic_name: item.callback for item in node.subscriptions}
    request.toggle()
    callbacks["/goal_update"](PoseStamped())
    callbacks["/target/status"](String(data="lost"))
    callbacks["/follow/search_goal"](PoseStamped())
    callbacks["/follow/search_status"](String(data="search expired"))
    events.dispatch()
    assert_that(
        (request.released(), view.labels),
        equal_to((True, ["Cancel follow", "Follow cube"])),
        "expired search did not release the shared Follow session",
    )
