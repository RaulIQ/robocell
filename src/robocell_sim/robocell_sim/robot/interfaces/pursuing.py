"""The operator and target events that govern a navigation goal."""

from dataclasses import dataclass
from typing import Literal, Protocol, final

Stage = Literal[
    "idle", "pending", "seeking", "active", "viewpoint",
    "canceling", "leaving", "arrived", "blocked",
]
Event = Literal[
    "sent", "accepted", "rejected", "cancel", "refused",
    "canceled", "aborted", "succeeded", "finished",
]
Decision = Literal["start", "cancel", "wait"]


class Pursuing(Protocol):
    """Track the operator request, target visibility and goal progress."""

    def toggle(self) -> "Pursuing":
        """Reverse the operator's follow request."""
        ...

    def sight(self, *, visible: bool) -> "Pursuing":
        """Record whether a usable target is visible."""
        ...

    def seek(self, *, changed: bool = False) -> "Pursuing":
        """Accept a viewpoint after the requested target has been seen."""
        ...

    def searching(self) -> bool:
        """Indicate that the active goal is a search viewpoint."""
        ...

    def goal(self, stage: Stage) -> "Pursuing":
        """Record the goal's action state."""
        ...

    def event(self, event: Event, *, changed: bool = False) -> "Outcome":
        """Apply one action response to the submitted goal."""
        ...

    def decision(self) -> Decision:
        """Decide whether Nav2 should start, cancel or wait."""
        ...

    def requested(self) -> bool:
        """Tell the panel whether the operator has requested following."""
        ...

    def stopping(self) -> bool:
        """Hold motion at zero until Nav2 releases a withdrawn request."""
        ...

    def released(self) -> bool:
        """Tell whether Home can take over navigation."""
        ...


@final
@dataclass(frozen=True)
class Outcome:
    """Describe the next pursuit and any viewpoint to report to Search."""

    pursuit: Pursuing
    event: str
    report: bool = False
