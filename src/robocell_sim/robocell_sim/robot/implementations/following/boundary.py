"""Reachable free-space boundaries toward an unknown navigation target."""

from collections.abc import Callable, Sequence
from dataclasses import dataclass
from functools import partial
from math import dist
from typing import final, override

from robocell_sim.robot.implementations.following.floor import Floor
from robocell_sim.robot.interfaces.selection import Selection
from robocell_sim.robot.interfaces.space import Cell


@final
@dataclass(frozen=True)
class Boundary(Selection):
    """Select the reachable frontier nearest to the requested target."""

    _cells: Sequence[int]
    _width: int
    _eligible: Callable[[Cell], bool] = lambda _: True

    @override
    def choose(self, robot: Cell, target: Cell) -> tuple[Cell, ...]:
        if self._width <= 0 or len(self._cells) % self._width:
            error = "Boundary requires a rectangular nonempty grid"
            raise ValueError(error)
        floor = Floor(self._cells, self._width)
        if not floor.unknown(target):
            points = (point for point, _ in floor.reachable(robot))
            return (target,) if target in points else ()
        frontiers = [
            point
            for point, _ in floor.reachable(robot, frontiers=True)
            if self._eligible(point)
        ]
        return (min(frontiers, key=partial(dist, target)),) if frontiers else ()
