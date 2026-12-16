"""Operator requests and target observations shared by both clients."""

from collections.abc import Callable
from typing import TYPE_CHECKING, Protocol

from std_msgs.msg import String

if TYPE_CHECKING:
    from robocell_sim.ros.interfaces.following import Following

__all__ = ["Dispatch", "FollowRequest", "String"]


class Dispatch(Protocol):
    """Deliver ROS events on the client's event loop."""

    def __call__[T](self, callback: Callable[[T], None], /) -> Callable[[T], None]:
        """Adapt a callback to the client's execution context."""
        ...


class FollowRequest(Protocol):
    """Control the current pursuit without exposing the action handle."""

    def toggle(self) -> None: ...
    def stop(self) -> None: ...
    def update(self) -> None: ...
    def status(self) -> "Following": ...
