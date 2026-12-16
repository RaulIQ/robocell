"""Navigation requests shared by operators and experiments."""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, Literal, Protocol, final

if TYPE_CHECKING:
    from nav2_msgs.action import NavigateToPose
    from rclpy.task import Future

    from robocell_sim.robot.interfaces.pursuing import Pursuing
    from robocell_sim.robot.interfaces.returning import Returning

Mode = Literal["follow", "home"]


@final
@dataclass(frozen=True)
class Status:
    """Navigation decisions and their last reported outcomes."""

    pursuit: Pursuing
    target: str
    home: Returning
    trip: str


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

    def status(self) -> Status:
        """Observe both requests on the same event loop."""
        ...


class Endpoint(Protocol):
    """Nav2 operations shared by Follow, Search and Home."""

    def server_is_ready(self) -> bool:
        """Check whether Nav2 accepts requests."""
        ...

    def send_goal_async(self, goal: NavigateToPose.Goal, /) -> Future:
        """Submit a goal and report acceptance asynchronously."""
        ...
