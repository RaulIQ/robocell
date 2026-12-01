"""Operator command for returning to the initial map position."""

from typing import Protocol


class Home(Protocol):
    """A command that sends the robot toward its initial map position."""

    def home(self) -> None:
        """Send the home goal when its map transform is available."""
        ...
