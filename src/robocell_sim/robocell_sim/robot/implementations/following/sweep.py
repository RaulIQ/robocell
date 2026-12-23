"""Preflight clearance for the entire rotating footprint."""

from collections.abc import Sequence
from dataclasses import dataclass
from itertools import product
from math import floor, hypot, isfinite
from typing import final

from robocell_sim.robot.interfaces.searching import Point

PADDING = 0.01
RADIUS = hypot(0.166 + PADDING, 0.141 + PADDING)
_LETHAL = 100
_LIMIT = 64


@final
@dataclass(frozen=True)
class Sweep:
    """Reject unknown or lethal cells touching the padded swept disk."""

    _cells: Sequence[int]
    _width: int
    _spacing: float

    def __call__(self, point: Point) -> bool:
        """Check grid-relative metres, including cells crossing the boundary."""
        size = self._spacing
        if not (isfinite(size) and size >= RADIUS / _LIMIT and self._width > 0):
            return False
        x, y = point
        return all(
            0 <= i < self._width
            and 0 <= j < len(self._cells) // self._width
            and 0 <= self._cells[j * self._width + i] < _LETHAL
            for i, j in product(
                range(
                    floor((x - RADIUS) / size), floor((x + RADIUS) / size) + 1
                ),
                range(
                    floor((y - RADIUS) / size), floor((y + RADIUS) / size) + 1
                ),
            )
            if hypot(
                max(i * size - x, 0.0, x - (i + 1) * size),
                max(j * size - y, 0.0, y - (j + 1) * size),
            )
            <= RADIUS
        )
