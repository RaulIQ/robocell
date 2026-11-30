"""One aged body-command path for every operator source."""

from typing import Protocol

Command = tuple[float, float, float]


class Control(Protocol):
    """Application input with its original source time."""

    def steer(self, velocity: tuple[float, float], moment: float) -> "Control":
        """Accept a newer source command with its original monotonic time."""
        ...

    def reading(self) -> Command:
        """Return body velocity with its original source time."""
        ...
