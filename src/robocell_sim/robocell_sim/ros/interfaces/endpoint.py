"""Nav2 action submission."""

from __future__ import annotations

from typing import TYPE_CHECKING, Protocol

if TYPE_CHECKING:
    from nav2_msgs.action import NavigateToPose
    from rclpy.task import Future


class Endpoint(Protocol):
    """Nav2 operations shared by Follow, Search and Home."""

    def server_is_ready(self) -> bool:
        """Check whether Nav2 accepts requests."""
        ...

    def send_goal_async(self, goal: NavigateToPose.Goal, /) -> Future:
        """Submit a goal and report acceptance asynchronously."""
        ...
