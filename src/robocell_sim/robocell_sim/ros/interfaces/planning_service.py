"""ROS action endpoint for target paths."""

from __future__ import annotations

from typing import TYPE_CHECKING, Protocol

if TYPE_CHECKING:
    from nav2_msgs.action import ComputePathToPose
    from rclpy.task import Future


class Service(Protocol):
    """Submit only planning requests."""

    def server_is_ready(self) -> bool:
        """Check availability without blocking the node."""
        ...

    def send_goal_async(self, goal: ComputePathToPose.Goal, /) -> Future:
        """Request a path between explicit endpoints."""
        ...
