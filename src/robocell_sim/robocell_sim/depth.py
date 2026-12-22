"""Depth evidence for a collision."""

from collections.abc import Sequence
from dataclasses import dataclass
from math import isfinite
from statistics import median
from typing import final

_MIN_TRAVEL = 0.1
_MIN_POINTS = 60


@final
@dataclass(frozen=True)
class Depth:
    """Overlapping depth returns at the beginning of a straight run."""

    _before: Sequence[float]

    def __call__(self, ranges: Sequence[float], travel: float) -> bool:
        """Detect wheel travel while overlapping ranges remain stationary."""
        if len(self._before) != len(ranges) or travel < _MIN_TRAVEL:
            return False
        changes = [
            abs(left - right)
            for left, right in zip(self._before, ranges, strict=True)
            if isfinite(left) and isfinite(right)
        ]
        return len(changes) >= _MIN_POINTS and median(changes) < 0.45 * travel
