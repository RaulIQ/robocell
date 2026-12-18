"""Reachability on a navigation map."""

from typing import Protocol

from robocell_sim.robot.implementations.following.boundary import Cell
from robocell_sim.robot.interfaces.searching import Point


class Terrain(Protocol):
    """Connect metric positions to traversable cells."""

    def cell(self, point: Point) -> Cell:
        """Locate the cell containing a metric position."""
        ...

    def center(self, cell: Cell) -> Point:
        """Locate the center of the cell in meters."""
        ...

    def occupancy(self, cell: Cell) -> str:
        """Describe occupancy even outside the map."""
        ...

    def choose(self, robot: Cell, target: Cell) -> Cell:
        """Select a reachable cell toward the target."""
        ...
