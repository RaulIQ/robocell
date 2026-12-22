"""Projection of the target's observed direction onto the map."""

from dataclasses import dataclass
from typing import final

from robocell_sim.robot.interfaces.searching import Point
from robocell_sim.robot.interfaces.space import Cell


@final
@dataclass(frozen=True)
class Corridor:
    """Locate points along and across the last direction of travel."""

    _last: Cell
    _direction: Point
    _length: float

    def __call__(self, meters: float, lateral: float) -> Cell:
        """Convert metric offsets to cell coordinates."""
        dx, dy = self._direction
        return (
            round(self._last[0] + (meters * dx - lateral * dy) / self._length),
            round(self._last[1] + (meters * dy + lateral * dx) / self._length),
        )
