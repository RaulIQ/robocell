"""Operator requests and target observations shared by both clients."""

from typing import Protocol

from robocell_algorithms.interfaces.pursuing import Progress

from robocell_sim.ros.interfaces.dispatch import Dispatch
from robocell_sim.ros.messages import String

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

    def released(self) -> bool:
        """Check whether Follow and Search have relinquished motion."""
        ...

    def status(self) -> tuple[Progress, str]:
        """Report pursuit and target status."""
        ...
