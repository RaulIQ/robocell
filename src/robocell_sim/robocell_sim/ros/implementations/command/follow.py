"""Connect operator intent, target observations and Nav2 for one client."""

from collections.abc import Callable
from typing import TYPE_CHECKING

from rclpy.node import Node

from robocell_sim.display.interfaces.follow_view import FollowView
from robocell_sim.robot.implementations.following.pursuit import Pursuit
from robocell_sim.ros.implementations.command.navigated import Navigated
from robocell_sim.ros.implementations.command.requested import Requested, session
from robocell_sim.ros.interfaces.follow_request import Dispatch, FollowRequest, String
from robocell_sim.ros.interfaces.navigation import Endpoint
from robocell_sim.ros.messages import PoseStamped

if TYPE_CHECKING:
    from rclpy.action.client import ClientGoalHandle


def follow(
    node: Node,
    navigation: Endpoint,
    view: FollowView,
    stop: Callable[[], None],
    dispatch: Dispatch,
) -> FollowRequest:
    """Bind the same Follow and Search lifecycle to either event loop."""
    target: list[tuple[PoseStamped, float]] = []
    goals: list[tuple[ClientGoalHandle, bool]] = []
    pursuit = [Pursuit(_intent="stop", _stage="idle", _visible=False)]
    request = Requested(
        target, pursuit, view, session(node, pursuit, lambda: action.transition())
    )
    action = Navigated(
        navigation,
        (target, goals, pursuit),
        view,
        (
            stop,
            request.lose,
            dispatch,
            node.create_publisher(PoseStamped, "/follow/failed_viewpoint", 1).publish,
        ),
    )
    node.create_subscription(PoseStamped, "/goal_update", dispatch(request.observe), 1)
    node.create_subscription(PoseStamped, "/follow/search_goal", dispatch(request.search), 1)
    node.create_subscription(String, "/target/status", dispatch(request.status), 1)
    node.create_subscription(String, "/follow/search_status", dispatch(request.status), 1)
    return request
