"""A metric forecast on the validated segment of a passage."""

from collections.abc import Callable
from dataclasses import dataclass
from itertools import chain, pairwise, starmap
from math import atan2, dist, hypot, inf, isfinite
from typing import Protocol, final, override

from robocell_sim.robot.implementations.following.traced import Traced
from robocell_sim.robot.interfaces.estimating import Estimate
from robocell_sim.robot.interfaces.forecasting import (
    Forecasting,
    Goal,
    Prediction,
)
from robocell_sim.robot.interfaces.searching import Point, Trail

_PRECISION = 1e-9


class _Separation(Protocol):
    """Distance from the robot to a section of the route."""

    def __call__(self, path: Trail) -> float: ...
    def segment(self, start: Point, end: Point) -> float: ...


@final
@dataclass(frozen=True)
class _Proximity(_Separation):
    """Compare approaches on opposite legs of a turn."""

    _robot: Point

    @override
    def __call__(self, path: Trail) -> float:
        return min(starmap(self.segment, pairwise(path)))

    @override
    def segment(self, start: Point, end: Point) -> float:
        x, y = start
        dx, dy = end[0] - x, end[1] - y
        length = dx * dx + dy * dy
        if not length:
            return dist(start, self._robot)
        dot = (self._robot[0] - x) * dx + (self._robot[1] - y) * dy
        ratio = max(0.0, min(dot / length, 1.0))
        return dist((x + ratio * dx, y + ratio * dy), self._robot)


@final
@dataclass(frozen=True)
class Forecast(Forecasting):
    """Keep the original capture as the origin of travel after replanning."""

    _path: Trail
    _trail: Trail
    _distance: float
    _reachable: Callable[[Point], bool]

    @override
    def predict(self, motion: Estimate, now: int, robot: Point) -> Prediction:
        if not motion or not motion[3] or motion[0] < 0:
            return ()
        capture, _, velocity, _ = motion
        travel = hypot(*velocity) * ((now - capture) / 1e9)
        return self.advance(travel, robot)

    @override
    def advance(self, travel: float, robot: Point) -> Prediction:
        coordinates = chain.from_iterable((*self._trail, *self._path, robot))
        if (
            not self._path
            or not 0 < travel < inf
            or not all(map(isfinite, coordinates))
        ):
            return ()
        travelled, remaining = self.locate(travel)
        return (
            travelled[-1],
            self.standoff((*self._trail, *travelled), robot)
            if remaining < travel
            else (),
            remaining,
        )

    @override
    def locate(self, travel: float) -> tuple[Trail, float]:
        for index, (start, end) in enumerate(pairwise(self._path)):
            length = dist(start, end)
            if 0 < travel <= length:
                fraction = travel / length
                x, y = start
                target = (
                    x + (end[0] - x) * fraction,
                    y + (end[1] - y) * fraction,
                )
                return (*self._path[: index + 1], target), 0.0
            travel -= length
        return self._path, travel

    @override
    def standoff(self, route: Trail, robot: Point) -> Goal:
        if not isfinite(self._distance) or self._distance <= 0:
            error = "Forecast requires a positive finite stand-off"
            raise ValueError(error)
        approach = Traced(route[:-1], self._distance).shorten(route[-1])
        if not approach:
            return ()
        goal = approach[-1]
        ahead = (goal, *route[len(approach) - 1 :])
        proximity = _Proximity(robot)
        return (
            self.aim(ahead)
            if proximity(ahead) >= proximity(approach) and self._reachable(goal)
            else ()
        )

    @override
    def aim(self, path: Trail) -> Goal:
        for start, end in pairwise(path):
            if dist(start, end) > _PRECISION:
                return path[0], atan2(end[1] - start[1], end[0] - start[0])
        return ()
