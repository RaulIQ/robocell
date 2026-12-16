"""The operator and target events that govern a navigation goal."""

from typing import Literal, Protocol

Stage = Literal["idle", "pending", "active", "viewpoint", "arrived", "blocked"]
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
