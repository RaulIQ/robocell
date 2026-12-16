"""Navigation requests shared by operators and experiments."""

from __future__ import annotations

from typing import TYPE_CHECKING, Literal, Protocol

if TYPE_CHECKING:
    from nav2_msgs.action import NavigateToPose
    from rclpy.task import Future

    from robocell_sim.ros.interfaces.follow_request import String
    from robocell_sim.ros.interfaces.home import Home
    from robocell_sim.ros.messages import PoseStamped

Mode = Literal["follow", "home"]


class Navigation(Protocol):
    """Control Follow, Search and Home from a single event loop."""

    def toggle(self, mode: Mode) -> None:
        """Request or cancel a navigation mode."""
        ...

    def stop(self) -> None:
        """Withdraw every autonomous request."""
        ...

    def update(self) -> None:
        """Check observation and map freshness."""
        ...

    def available(self) -> bool:
        """Check whether Home can be requested."""
        ...

    def released(self) -> bool:
        """Check whether all autonomous goals have ended."""
        ...


class Routing(Protocol):
    """Apply Home decisions through the map and action endpoint."""

    def send(self, pose: PoseStamped) -> None:
        """Submit the saved map pose."""
        ...

    def advance(self, origin: Home, *, released: bool) -> None:
        """Apply one decision after checking the pursuit."""
        ...

    def recover(self, status: String) -> None:
        """Interpret the localization status."""
        ...


class Endpoint(Protocol):
    """Nav2 operations shared by Follow, Search and Home."""

    def server_is_ready(self) -> bool:
        """Check whether Nav2 accepts requests."""
        ...

    def send_goal_async(self, goal: NavigateToPose.Goal, /) -> Future:
        """Submit a goal and report acceptance asynchronously."""
        ...
