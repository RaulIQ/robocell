"""A reachable view of the corridor where the target disappeared."""

from collections.abc import Sequence
from dataclasses import dataclass
from math import ceil, dist, hypot
from typing import final, override

from robocell_sim.robot.implementations.following.boundary import Boundary
from robocell_sim.robot.implementations.following.corridor import Corridor
from robocell_sim.robot.implementations.following.floor import Floor
from robocell_sim.robot.interfaces.positioning import (
    Goals,
    Positioning,
    Projection,
)
from robocell_sim.robot.interfaces.space import Cell, Space, Steps

_MIN_TRAVEL = 0.1
_REJECTION_RADIUS = 0.2
_SEARCH_RADIUS = 0.9
_MIN_MOVE = 0.18


@final
@dataclass(frozen=True)
class Vantage(Positioning):
    """Seek a clear view while avoiding previously rejected positions."""

    _cells: Sequence[int]
    _width: int
    _spacing: float
    _failed: tuple[Cell, ...] = ()

    @override
    def choose(
        self, robot: Cell, previous: Cell, last: Cell
    ) -> tuple[Cell, ...]:
        floor = Floor(self._cells, self._width)
        if self._spacing <= 0 or robot not in floor:
            return ()
        direction = last[0] - previous[0], last[1] - previous[1]
        if hypot(*direction) * self._spacing < _MIN_TRAVEL:
            direction = last[0] - robot[0], last[1] - robot[1]
        length = hypot(*direction) * self._spacing
        return (
            self.select(floor, robot, Corridor(last, direction, length))
            if length
            else ()
        )

    @override
    def eligible(self, point: Cell) -> bool:
        return all(
            dist(point, blocked) * self._spacing > _REJECTION_RADIUS
            for blocked in self._failed
        )

    @override
    def candidates(self, floor: Space, robot: Cell, goals: Goals) -> Steps:
        stride = max(1, round(0.12 / self._spacing))
        clearance = ceil(0.19 / self._spacing)
        offsets = (-clearance, 0, clearance)
        for point, steps in floor.reachable(robot, ceil(3.0 / self._spacing)):
            x, y = point
            if x % stride or y % stride:
                continue
            if (
                min(dist(point, goal) for goal in goals) * self._spacing
                < _SEARCH_RADIUS
                and dist(point, robot) * self._spacing > _MIN_MOVE
                and self.eligible(point)
                and all(
                    floor.clear(point, (x + ox, y + oy))
                    for ox in offsets
                    for oy in offsets
                )
            ):
                yield point, steps

    @override
    def select(
        self, floor: Space, robot: Cell, project: Projection
    ) -> tuple[Cell, ...]:
        approach = project(-0.65, 0.0)
        preferred = project(0.0, 0.0) if self._failed else approach
        goals = preferred, approach
        corridor = tuple(
            project(meters, lateral)
            for meters in (0.0, 0.35, 0.7, 1.05)
            for lateral in (-0.25, 0.0, 0.25)
        )
        options = []
        for point, steps in self.candidates(floor, robot, goals):
            visible = sum(floor.clear(point, target) for target in corridor)
            if visible:
                travel = steps * self._spacing / 0.22
                score = (
                    dist(point, preferred) * self._spacing
                    + 0.04 * travel
                    - 1.6 * visible / len(corridor)
                )
                options.append((score, point))
        return (
            (min(options)[1],)
            if options
            else self.fallback(floor, robot, goals)
        )

    @override
    def fallback(
        self, floor: Space, robot: Cell, goals: Goals
    ) -> tuple[Cell, ...]:
        for target in goals:
            if floor.unknown(target):
                return Boundary(self._cells, self._width, self.eligible).choose(
                    robot, target
                )
        return ()
