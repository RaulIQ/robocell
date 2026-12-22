"""Nav2 action events for the owner of a submitted destination."""

from collections.abc import Callable
from typing import Protocol


class Replies(Protocol):
    """Apply action outcomes to the mode that submitted the goal."""

    def accepted(self, watch: Callable[[], None]) -> None:
        """Record acceptance and start watching for a possibly ready result."""
        ...

    def rejected(self) -> None:
        """Release a goal that Nav2 declined."""
        ...

    def fault(self) -> None:
        """Withdraw motion while the outcome remains uncertain."""
        ...

    def refused(self, *, failed: bool) -> None:
        """Distinguish a lost cancellation response from a known refusal."""
        ...

    def completed(self, status: int) -> None:
        """Apply a confirmed terminal status."""
        ...
