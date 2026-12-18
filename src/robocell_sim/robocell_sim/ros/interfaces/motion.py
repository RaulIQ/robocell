"""Timing of mobile workshop targets."""

from typing import Protocol


class Motion(Protocol):
    """Clocked target motion."""

    def __call__(self, elapsed: float) -> "Motion":
        """Advance the targets and schedule their next publication."""
        ...
