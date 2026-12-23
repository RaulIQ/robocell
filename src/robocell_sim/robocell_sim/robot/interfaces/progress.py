"""Ownership of an autonomous pursuit."""

from typing import Literal, Protocol

Decision = Literal["start", "cancel", "wait"]


class Progress(Protocol):
    """Expose the current pursuit decisions to the operator."""

    def searching(self) -> bool:
        """Indicate that the active goal is a search viewpoint."""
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

    def released(self, *, motion: bool = False) -> bool:
        """Check either just Nav2 ownership or the entire operator request."""
        ...
