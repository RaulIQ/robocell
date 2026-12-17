"""Reacquisition from the target's observed track."""

from dataclasses import dataclass, replace
from math import dist
from typing import Self, final, override

from robocell_sim.robot.implementations.detection.recent import OBSERVATION
from robocell_sim.robot.interfaces.searching import (
    Decision,
    History,
    Point,
    Rejected,
    Searching,
    Track,
    Trail,
)


@final
@dataclass(frozen=True)
class Search(Searching):
    """Bound each search by the acquisition time of the last sighting."""

    _timeout: int
    _history: History = ()
    _trail: Trail = ()
    _rejected: Rejected = ()

    @override
    def remember(self, stamp: int, point: Point) -> Self:
        if self._history and stamp <= self._history[-1][0]:
            return self
        trail = self._trail
        if not trail or dist(point, trail[-1]) >= 0.1:
            trail = (*trail, point)[-40:]
        history = tuple(
            item for item in self._history if stamp - item[0] <= 1_500_000_000
        )
        return replace(
            self,
            _history=(*history, (stamp, point))[-64:],
            _trail=trail,
            _rejected=(),
        )

    @override
    def reject(self, stamp: int, point: Point) -> Self:
        if not self._history or stamp < self._history[-1][0]:
            return self
        return replace(self, _rejected=(*self._rejected, point))

    @override
    def advance(self, now: int, *, mapped: bool) -> tuple[Self, Decision]:
        if not self._history:
            return self, "wait"
        age = now - self._history[-1][0]
        if age in OBSERVATION:
            return self, "follow"
        if age >= self._timeout:
            return self.stop(), "expire"
        return self, "viewpoint" if mapped and age > 0 else "wait"

    @override
    def stop(self) -> Self:
        return replace(self, _history=(), _trail=(), _rejected=())

    @override
    def track(self) -> Track:
        return self._history, self._trail, self._rejected
