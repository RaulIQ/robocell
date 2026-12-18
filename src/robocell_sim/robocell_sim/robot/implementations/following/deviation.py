"""Lateral distance from a straight approach."""

from dataclasses import dataclass
from math import dist
from typing import final

from robocell_sim.robot.interfaces.searching import Point


@final
@dataclass(frozen=True)
class Deviation:
    """Measure how far a sighting lies from the line through two points."""

    _start: Point
    _goal: Point

    def __call__(self, point: Point) -> float:
        """Compute the perpendicular distance in meters."""
        x, y = self._start
        dx, dy = self._goal[0] - x, self._goal[1] - y
        return abs((point[0] - x) * dy - (point[1] - y) * dx) / dist(
            self._start, self._goal
        )
