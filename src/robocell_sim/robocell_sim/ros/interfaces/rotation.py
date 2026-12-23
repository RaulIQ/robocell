"""Nav2 in-place rotation."""

from __future__ import annotations

from typing import TYPE_CHECKING, Protocol

if TYPE_CHECKING:
    from nav2_msgs.action import Spin
    from rclpy.task import Future


class Rotation(Protocol):
    """Submit an in-place turn through the behavior server."""

    def server_is_ready(self) -> bool:
        """Check behavior server availability."""
        ...

    def send_goal_async(self, goal: Spin.Goal, /) -> Future:
        """Send a bounded Spin goal."""
        ...
