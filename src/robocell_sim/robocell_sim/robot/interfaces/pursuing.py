"""The operator and target events that govern a navigation goal."""

from typing import Literal, Protocol

from robocell_sim.robot.interfaces.progress import Decision, Progress
from robocell_sim.robot.interfaces.response import Response

__all__ = [
    "Decision",
    "Event",
    "Outcome",
    "Progress",
    "Pursuing",
    "Response",
    "Stage",
]

Stage = Literal[
    "idle",
    "pending",
    "seeking",
    "active",
    "viewpoint",
    "canceling",
    "leaving",
    "arrived",
    "blocked",
]
Event = Literal[
    "sent",
    "accepted",
    "rejected",
    "cancel",
    "refused",
    "canceled",
    "aborted",
    "succeeded",
    "finished",
]


class Pursuing(Protocol):
    """Track the operator request, target visibility and goal progress."""

    def toggle(self) -> "Pursuing":
        """Reverse the operator's follow request."""
        ...

    def sight(self, *, visible: bool) -> "Pursuing":
        """Record whether a usable target is visible."""
        ...

    def seek(
        self, *, changed: bool = False, supersede: bool = False
    ) -> "Pursuing":
        """Accept a viewpoint after the requested target has been seen."""
        ...

    def status(self) -> "Progress":
        """Describe the current request and ownership."""
        ...

    def response(self) -> "Response":
        """Bind Nav2 replies to the current pursuit."""
        ...


Outcome = tuple[Pursuing, str, bool]
