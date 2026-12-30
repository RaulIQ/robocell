"""Candidate selection in the current camera view."""

from typing import Protocol

from robocell_core.searching import Point
from robocell_core.seeking import Projection, View


class Viewing(Protocol):
    """Offer a camera position outside the previously rejected ones."""

    def __call__(self, previous: Point, last: Point) -> Projection:
        """Supply robot-frame sightings and a map-frame choice."""
        ...

    def choose(
        self,
        robot: Point,
        track: tuple[Point, Point],
        rejected: tuple[Point, ...],
        /,
    ) -> View:
        """Select a reachable position that faces the missing target."""
        ...
