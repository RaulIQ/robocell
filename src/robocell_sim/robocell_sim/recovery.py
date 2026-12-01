"""Evidence used to protect the map when wheel odometry disagrees with depth."""

from collections.abc import Sequence
from math import dist, isfinite, remainder, tau
from statistics import median

_MIN_TRAVEL = 0.1
_MIN_POINTS = 60
_CONFIRMATIONS = 1
_TOLERANCE = 0.08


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


def confirmed(
    correction: tuple[float, float, float],
    history: Sequence[tuple[float, float, float]],
) -> bool:
    """Require two accepted matches with a consistent map correction."""
    return len(history) == _CONFIRMATIONS and all(
        dist(correction[:2], previous[:2]) < _TOLERANCE
        and abs(remainder(correction[2] - previous[2], tau)) < _TOLERANCE
        for previous in history
    )
