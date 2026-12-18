"""A route along a moving target's observed track."""

from typing import Protocol

from robocell_sim.robot.interfaces.searching import Point, Trail


class Routing(Protocol):
    """Offer a waypoint when the observed trail leads toward the target."""

    def __call__(self, target: Point, robot: Point) -> Trail:
        """Choose the next waypoint or leave the direct approach available."""
        ...

    def shorten(self, target: Point) -> Trail:
        """End the trail at the requested distance behind the target."""
        ...
