"""Candidate selection in the current camera view."""

from typing import Protocol

from robocell_sim.robot.interfaces.searching import Point
from robocell_sim.robot.interfaces.seeking import Projection, View


class Viewing(Protocol):
    """Offer a camera position outside the previously rejected ones."""

    def __call__(self, previous: Point, last: Point) -> Projection:
        """Supply robot-frame sightings and a map-frame choice."""
        ...

    def heading(
        self, robot: Point, track: tuple[Point, Point], point: Point
    ) -> float:
        """Face the direction of travel from the chosen position."""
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
