"""Ownership of navigation during a return to the start pose."""

from typing import Literal, Protocol

Action = Literal["start", "cancel", "hold", "wait"]
Event = Literal[
    "request",
    "stop",
    "recovering",
    "ready",
    "failed",
    "sent",
    "accepted",
    "cancel",
    "finished",
    "rejected",
    "succeeded",
    "refused",
]


class Returning(Protocol):
    """Decide when Home can take over, pause or relinquish motion."""

    def event(self, event: Event, *, now: int = 0) -> "Returning":
        """Apply an operator command, localization update or action response."""
        ...

    def decision(self, *, released: bool, now: int = 0) -> Action:
        """Choose the next action given ownership of the previous pursuit."""
        ...

    def busy(self) -> bool:
        """Tell whether a Home request or goal still owns navigation."""
        ...

    def paused(self) -> bool:
        """Tell whether Home is waiting to resume after recovery."""
        ...

    def available(self) -> bool:
        """Tell whether localization permits a new request."""
        ...
