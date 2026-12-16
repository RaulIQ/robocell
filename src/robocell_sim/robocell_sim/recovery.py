"""Evidence used to protect the map when wheel odometry disagrees with depth."""

from collections.abc import Sequence
from dataclasses import dataclass, replace
from math import dist, isfinite, remainder, tau
from statistics import median
from typing import Literal, final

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


def released(impact: float, speed: float) -> bool:
    """Accept new evidence once the wheels stop or reverse after contact."""
    return abs(speed) <= 0.02 or impact * speed < 0


def accepted(stamp: int, previous: int, loop: int, proximity: int) -> bool:
    """Count each new accepted RTAB-Map observation once."""
    return stamp > previous and (loop > 0 or proximity > 0)


def retained(match: Match, history: Sequence[Match]) -> Match:
    """Keep a visual reference until another visual observation replaces it."""
    if history and history[-1].loop > 0 and match.loop <= 0:
        return history[-1]
    return match


def confirmed(match: Match, history: Sequence[Match]) -> bool:
    """Require agreement across distinct map reference nodes."""
    return len(history) == _CONFIRMATIONS and all(
        any(
            node > 0 and node not in (previous.loop, previous.proximity)
            for node in (match.loop, match.proximity)
        )
        and dist(match.correction[:2], previous.correction[:2]) < _TOLERANCE
        and abs(remainder(match.correction[2] - previous.correction[2], tau))
        < _TOLERANCE
        for previous in history
    )


@final
@dataclass(frozen=True)
class Recovery:
    """Track a localization attempt until RTAB-Map confirms mapping again."""

    phase: Literal["mapping", "entering", "localization", "leaving"] = "mapping"
    started: int = 0
    failed: bool = False
    confirmations: tuple[Match, ...] = ()

    @property
    def mode(self) -> str:
        return "mapping" if self.phase in {"mapping", "entering"} else "localization"

    @property
    def requested(self) -> str:
        return "mapping" if self.phase in {"mapping", "leaving"} else "localization"

    def trigger(self, stamp: int) -> "Recovery":
        if self.phase == "mapping":
            return Recovery("entering", stamp)
        if self.phase == "localization" and self.failed:
            return Recovery("localization", stamp)
        return self

    def advance(self, stamp: int) -> "Recovery":
        if not self.failed and self.phase != "mapping" and stamp - self.started > 25_000_000_000:
            return replace(self, failed=True)
        return self

    def acknowledge(self) -> "Recovery":
        if self.phase == "entering":
            return replace(self, phase="localization")
        if self.phase == "leaving":
            return Recovery()
        return self

    def observe(self, observation: Match) -> "Recovery":
        if self.phase != "localization":
            return self
        return replace(
            self,
            phase="leaving" if confirmed(observation, self.confirmations) else "localization",
            confirmations=(retained(observation, self.confirmations),),
        )
