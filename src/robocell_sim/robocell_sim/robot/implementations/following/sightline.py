"""Metric direction for seeking the missing target."""

from collections.abc import Callable
from dataclasses import dataclass
from math import atan2, dist, hypot
from typing import final

from robocell_sim.robot.interfaces.positioning import Positioning
from robocell_sim.robot.interfaces.searching import Point
from robocell_sim.robot.interfaces.space import Cell

_MIN_TRAVEL = 0.1


@final
@dataclass(frozen=True)
class Sightline:
    """Aim from a reachable position along the projected track."""

    _positions: Positioning
    _cell: Callable[[Point], Cell]
    _center: Callable[[Cell], Point]

    def __call__(
        self, robot: Point, track: tuple[Point, Point]
    ) -> tuple[tuple[Point, float], ...]:
        """Choose the corridor and bearing before rounding can alter travel."""
        previous, last = track
        start = robot if dist(previous, last) < _MIN_TRAVEL else previous
        direction = last[0] - start[0], last[1] - start[1]
        choices = self._positions.choose(
            self._cell(robot), self._cell(last), direction=direction
        )
        if not choices:
            return ()
        point = self._center(choices[0])
        scale = 0.7 / max(hypot(*direction), 0.001)
        heading = atan2(
            last[1] + scale * direction[1] - point[1],
            last[0] + scale * direction[0] - point[0],
        )
        return ((point, heading),)
