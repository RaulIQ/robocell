"""Reacquisition from the target's observed track."""

from dataclasses import dataclass, replace
from math import dist
from typing import Self, final, override

from robocell_sim.robot.implementations.detection.recent import OBSERVATION
from robocell_sim.robot.interfaces.searching import Decision, Point, Searching


@final
@dataclass(frozen=True)
class Search(Searching):
    """Bound each search by the acquisition time of the last sighting."""

    _timeout: int
    history: tuple[tuple[int, Point], ...] = ()
    trail: tuple[Point, ...] = ()
    rejected: tuple[Point, ...] = ()

    @override
    def remember(self, stamp: int, point: Point) -> Self:
        if self.history and stamp <= self.history[-1][0]:
            return self
        trail = self.trail
        if not trail or dist(point, trail[-1]) >= 0.1:
            trail = (*trail, point)[-40:]
        history = tuple(
            item for item in self.history if stamp - item[0] <= 1_500_000_000
        )
        return replace(
            self, history=(*history, (stamp, point))[-64:], trail=trail, rejected=()
        )

    @override
    def reject(self, stamp: int, point: Point) -> Self:
        if not self.history or stamp < self.history[-1][0]:
            return self
        return replace(self, rejected=(*self.rejected, point))

    @override
    def advance(self, now: int, *, mapped: bool) -> tuple[Self, Decision]:
        if not self.history:
            return self, "wait"
        age = now - self.history[-1][0]
        if age in OBSERVATION:
            return self, "follow"
        if age >= self._timeout:
            return self.stop(), "expire"
        return self, "viewpoint" if mapped and age > 0 else "wait"

    @override
    def stop(self) -> Self:
        return replace(self, history=(), trail=(), rejected=())
