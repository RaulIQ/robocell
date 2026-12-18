"""An approach along the target's observed track."""

from dataclasses import dataclass
from functools import partial
from math import dist
from typing import final, override

from robocell_sim.robot.implementations.following.deviation import Deviation
from robocell_sim.robot.interfaces.routing import Routing
from robocell_sim.robot.interfaces.searching import Point, Trail

_MIN_LENGTH = 0.1
_MIN_DEVIATION = 0.12
_MIN_DISTANCE = 0.7


@final
@dataclass(frozen=True)
class Traced(Routing):
    """Follow a receding target without cutting across a bend."""

    _trail: Trail
    _distance: float

    @override
    def __call__(self, target: Point, robot: Point) -> Trail:
        separation = dist(target, robot)
        path = self.shorten(target) if separation > self._distance else ()
        if not path or dist(robot, path[-1]) >= separation:
            return ()
        trail, goal = path[:-1], path[-1]
        start = min(trail, key=partial(dist, robot))
        if dist(start, goal) >= _MIN_LENGTH:
            deviation = Deviation(start, goal)
            corner = max(trail[trail.index(start) :], key=deviation)
            if (
                deviation(corner) > _MIN_DEVIATION
                and dist(corner, robot) > _MIN_DISTANCE
            ):
                goal = corner
        return (goal,)

    @override
    def shorten(self, target: Point) -> Trail:
        remaining = self._distance
        points = (*self._trail, target)
        for index in reversed(range(len(self._trail))):
            start, end = points[index : index + 2]
            length = dist(start, end)
            if length >= remaining:
                fraction = remaining / length
                goal = (
                    end[0] + fraction * (start[0] - end[0]),
                    end[1] + fraction * (start[1] - end[1]),
                )
                return (*points[: index + 1], goal)
            remaining -= length
        return ()
