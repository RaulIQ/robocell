"""Operator requests and target observations shared by both clients."""

from typing import TYPE_CHECKING, Protocol

from robocell_sim.ros.interfaces.dispatch import Dispatch
from robocell_sim.ros.messages import String

if TYPE_CHECKING:
    from robocell_sim.ros.interfaces.following import Following

__all__ = ["Dispatch", "FollowRequest", "String"]


class FollowRequest(Protocol):
    """Control the current pursuit without exposing the action handle."""

    def toggle(self) -> None:
        """Toggle the operator request."""
        ...

    def stop(self) -> None:
        """Withdraw the request."""
        ...

    def update(self) -> None:
        """Refresh observation deadlines."""
        ...

    def status(self) -> "Following":
        """Report pursuit and target status."""
        ...
