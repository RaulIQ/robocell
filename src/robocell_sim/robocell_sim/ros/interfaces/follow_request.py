"""Operator requests and target observations used to decide when to follow."""

from collections.abc import Callable
from typing import Protocol

from std_msgs.msg import String  # type: ignore[import-untyped]  # ROS generates message modules without types

from robocell_sim.ros.messages import PoseStamped

__all__ = ["Dispatch", "FollowRequest", "String"]


class Dispatch(Protocol):
    """Deliver ROS events on the client's event loop."""

    def __call__[T](self, callback: Callable[[T], None], /) -> Callable[[T], None]:
        """Adapt a callback to the client's execution context."""
        ...


class FollowRequest(Protocol):
    """Accept changes to operator intent and target visibility."""

    def observe(self, message: PoseStamped) -> None:
        """Remember a fresh target and reconsider the current goal."""
        ...

    def search(self, message: PoseStamped) -> None:
        """Consider a search viewpoint during an existing follow request."""
        ...

    def status(self, message: String) -> None:
        """Track detector status and cancel following when necessary."""
        ...

    def lose(self, reason: str) -> None:
        """Discard the current target without undoing the follow request."""
        ...

    def toggle(self) -> None:
        """Toggle the operator's follow request."""
        ...

    def stop(self) -> None:
        """Cancel following and require a new operator request to resume."""
        ...

    def released(self) -> bool:
        """Tell whether Follow has relinquished navigation."""
        ...

    def update(self) -> None:
        """Check target freshness and hold Stop until the action finishes."""
        ...
