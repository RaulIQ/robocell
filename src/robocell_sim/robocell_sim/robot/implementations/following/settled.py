"""Stand-off after a nearly stationary target disappears."""

from dataclasses import dataclass
from math import atan2, dist, hypot
from typing import final

from robocell_sim.robot.interfaces.searching import Point

_MIN_TRAVEL = 0.1
_MAX_BEARING = 0.25


@final
@dataclass(frozen=True)
class Settled:
    """Hold position for a nearby target centered in the robot frame."""

    _distance: float

    def __call__(self, previous: Point, last: Point) -> bool:
        """Check motion, separation and the last observed bearing."""
        return (
            dist(previous, last) < _MIN_TRAVEL
            and hypot(*last) <= self._distance + 0.12
            and abs(atan2(last[1], last[0])) <= _MAX_BEARING
        )
