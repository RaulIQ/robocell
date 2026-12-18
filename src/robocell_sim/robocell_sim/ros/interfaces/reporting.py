"""Controller and viewpoint publications for the active Follow request."""

from typing import Protocol

from rclpy.time import Time

from robocell_sim.robot.interfaces.seeking import Action, View


class Reporting(Protocol):
    """Emit the decisions of a target search."""

    def __call__(self, *, frontier: bool) -> None:
        """Report whether a frontier replaced the approach goal."""
        ...

    def select(self, name: str) -> None:
        """Publish the changed controller once."""
        ...

    def expire(self, request: bytes, stamp: int) -> None:
        """Announce expiry on the search status topic."""
        ...

    def publish(self, now: Time, view: View) -> None:
        """Send a search goal stamped on the simulation clock."""
        ...

    def notify(self, now: Time, event: Action) -> None:
        """Publish the expiry or viewpoint selected on this tick."""
        ...
