"""Evidence used to protect the map when wheel odometry disagrees with depth."""

from collections.abc import Sequence
from dataclasses import dataclass
from math import dist, isfinite, remainder, tau
from statistics import median
from typing import final

_MIN_TRAVEL = 0.1
_MIN_POINTS = 60
_CONFIRMATIONS = 1
_TOLERANCE = 0.08


@final
@dataclass(frozen=True)
class Match:
    """Map correction associated with an RTAB-Map reference observation."""

    loop: int
    proximity: int
    correction: tuple[float, float, float]


def blocked(before: Sequence[float], after: Sequence[float], travel: float) -> bool:
    """Detect wheel travel while overlapping depth returns stay in place."""
    if len(before) != len(after) or travel < _MIN_TRAVEL:
        return False
    changes = [
        abs(left - right)
        for left, right in zip(before, after, strict=True)
        if isfinite(left) and isfinite(right)
    ]
    return len(changes) >= _MIN_POINTS and median(changes) < 0.45 * travel


def accepted(stamp: int, previous: int, loop: int, proximity: int) -> bool:
    """Count each new accepted RTAB-Map observation once."""
    return stamp > previous and (loop > 0 or proximity > 0)


def confirmed(match: Match, history: Sequence[Match]) -> bool:
    """Require agreement across reference nodes or matching mechanisms."""
    return len(history) == _CONFIRMATIONS and all(
        (match.loop, match.proximity) != (previous.loop, previous.proximity)
        and dist(match.correction[:2], previous.correction[:2]) < _TOLERANCE
        and abs(remainder(match.correction[2] - previous.correction[2], tau))
        < _TOLERANCE
        for previous in history
    )
