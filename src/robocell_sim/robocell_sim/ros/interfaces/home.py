"""Operator command for returning to the initial map position."""

from typing import Protocol


class Home(Protocol):
    """A command that sends the robot toward its initial map position."""

    def observe(self) -> None:
        """Record the start pose when the map first becomes available."""
        ...

    def available(self) -> bool:
        """Check whether SLAM still publishes a current map transform."""
        ...

    def home(self) -> None:
        """Send the home goal when its map transform is available."""
        ...
