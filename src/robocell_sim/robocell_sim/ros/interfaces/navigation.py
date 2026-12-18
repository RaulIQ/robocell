"""Navigation requests shared by operators and experiments."""

from typing import Literal, Protocol

from robocell_sim.ros.interfaces.endpoint import Endpoint
from robocell_sim.ros.interfaces.status import Status

Mode = Literal["follow", "home"]
__all__ = ["Endpoint", "Mode", "Navigation", "Status"]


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

    def status(self) -> Status:
        """Observe both requests on the same event loop."""
        ...
