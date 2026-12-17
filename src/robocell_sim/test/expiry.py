"""Search expiry delivered to the current Follow request."""

from typing import TYPE_CHECKING

from rclpy.node import Node
from rclpy.wait_for_message import wait_for_message
from robocell_sim.ros.messages import GoalInfo, PoseStamped

if TYPE_CHECKING:
    from collections.abc import Callable


def session(node: Node) -> GoalInfo:
    """Read the session actually published by the client."""
    topic = node.resolve_topic_name("/follow/enabled")
    wait: Callable[..., tuple[bool, GoalInfo]] = wait_for_message
    received, session = wait(
        GoalInfo,
        node,
        topic,
        qos_profile=next(
            p.qos_profile for p in node.publishers if p.topic_name == topic
        ),
        time_to_wait=2.0,
    )
    if not received:
        error = "Follow did not publish its session"
        raise TimeoutError(error)
    return session


def expiry(node: Node, observation: PoseStamped) -> GoalInfo:
    """Echo the original request and the planner's sighting."""
    return GoalInfo(
        goal_id=session(node).goal_id,
        stamp=observation.header.stamp,
    )
