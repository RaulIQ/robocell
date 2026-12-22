"""Planar displacement between consecutive encoder readings."""

import math
from dataclasses import dataclass
from typing import final


@final
@dataclass(frozen=True)
class Displacement:
    """Motion along the midpoint heading of a turn."""

    _pose: tuple[float, float, float]

    def __call__(self, distance: float, turn: float) -> tuple[float, float]:
        """Advance the floor position from the previous pose."""
        x, y, angle = self._pose
        heading = angle + turn / 2
        return (
            x + distance * math.cos(heading),
            y + distance * math.sin(heading),
        )
