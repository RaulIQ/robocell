"""Reevaluate a recovery goal against the current map and capture clock."""

from collections.abc import Callable
from dataclasses import dataclass
from math import atan2, dist, pi, remainder
from typing import Protocol, final, override

from robocell_sim.robot.implementations.following.forecast import Forecast
from robocell_sim.robot.interfaces.estimating import Estimate
from robocell_sim.robot.interfaces.forecasting import Goal, Prediction
from robocell_sim.robot.interfaces.searching import Point, Trail

_SEPARATION = 0.200001
_HEADING = 0.25


class _Continuation(Protocol):
    """Offer only material changes and keep rejected destinations retired."""

    def candidates(self, points: Trail) -> Trail: ...
    def inspect(self, point: Point, last: Point, *, visible: bool) -> Goal: ...
    def follow(
        self,
        path: Trail,
        robot: Point,
        now: int,
        reachable: Callable[[Point], bool],
    ) -> Prediction: ...
    def choose(
        self, previous: Goal, proposed: Goal, reachable: Callable[[Point], bool]
    ) -> Goal: ...


@final
@dataclass(frozen=True)
class Continuation(_Continuation):
    """Track accumulated travel from the original capture on every new path."""

    _motion: Estimate
    _trail: Trail
    _distance: float
    _rejected: Trail

    @override
    def candidates(self, points: Trail) -> Trail:
        return tuple(
            point
            for point in points
            if all(
                dist(point, failed) > _SEPARATION for failed in self._rejected
            )
        )

    @override
    def inspect(self, point: Point, last: Point, *, visible: bool) -> Goal:
        if not self._motion or not self._motion[3]:
            return ()
        dx, dy = (
            (last[0] - point[0], last[1] - point[1])
            if visible and point != last
            else self._motion[2]
        )
        return point, atan2(dy, dx)

    @override
    def follow(
        self,
        path: Trail,
        robot: Point,
        now: int,
        reachable: Callable[[Point], bool],
    ) -> Prediction:
        return Forecast(path, self._trail, self._distance, reachable).predict(
            self._motion, now, robot
        )

    @override
    def choose(
        self, previous: Goal, proposed: Goal, reachable: Callable[[Point], bool]
    ) -> Goal:
        if (
            not proposed
            or not self.candidates((proposed[0],))
            or not reachable(proposed[0])
        ):
            return ()
        return (
            previous
            if previous
            and dist(previous[0], proposed[0]) <= _SEPARATION
            and abs(remainder(previous[1] - proposed[1], 2 * pi)) < _HEADING
            and reachable(previous[0])
            else proposed
        )
