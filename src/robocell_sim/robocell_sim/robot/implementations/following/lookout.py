"""Robot-side views of a partially observed corridor."""

from dataclasses import dataclass
from itertools import islice
from math import ceil, dist, sqrt
from typing import final, override

from robocell_sim.robot.implementations.following.waypoint import Waypoint
from robocell_sim.robot.interfaces.overlooking import Overlooking
from robocell_sim.robot.interfaces.passages import Region
from robocell_sim.robot.interfaces.resolving import Cells, Choice
from robocell_sim.robot.interfaces.space import Cell, Space

_INSCRIBED = 0.134
_SEPARATION = 0.2
_HORIZON = 1.05


@final
@dataclass(frozen=True)
class Lookout(Overlooking):
    """Observe the last sighting or a forward frontier without entering it."""

    _floor: Space
    _spacing: float
    _robot: Cell

    @override
    def reached(self) -> Region:
        floor = self._floor
        if self._robot not in floor or not floor.clear(
            self._robot, self._robot
        ):
            return frozenset()
        reach = (
            1
            if floor.unknown(self._robot)
            and self._spacing * sqrt(1.5**2 + 0.5**2) <= _INSCRIBED
            else 0
        )
        seeds = tuple(p for p, _ in floor.reachable(self._robot, reach))
        walk = (
            floor.reachable(seeds[0], ceil(6.0 / self._spacing))
            if seeds
            else ()
        )
        area = frozenset(cell for cell, _ in islice(walk, 12000))
        return area if area.issuperset(seeds) else frozenset()

    @override
    def ahead(self, trail: Cells, point: Cell) -> bool:
        x, y = trail[-1]
        dx, dy = x - trail[0][0], y - trail[0][1]
        u, v = point[0] - x, point[1] - y
        return (
            u * dx + v * dy > 0
            and u * dx + v * dy >= abs(u * dy - v * dx)
            and dist(point, trail[-1]) * self._spacing <= _HORIZON
        )

    @override
    def views(self, trail: Cells, reached: Region) -> Cells:
        floor = self._floor
        last = trail[-1]
        nearby = tuple(
            p
            for p in Waypoint(reached, self._spacing).options(
                (last,), frontier=True
            )
            if dist(p, last) < dist(self._robot, last)
        )
        direct = tuple(p for p in nearby if floor.clear(p, last))
        if len(direct) == len(nearby):
            return direct
        edges = tuple(
            p
            for p in reached
            if self.ahead(trail, p)
            and any(floor.reachable(p, 0, frontiers=True))
        )
        return direct + tuple(
            p
            for p in nearby
            if p not in direct
            and any(floor.clear(p, edge, known=True) for edge in edges)
        )

    @override
    def observe(self, trail: Cells, reached: Region) -> Choice:
        choices: list[Cell] = []
        for point in self.views(trail, reached):
            if all(
                round(dist(point, p) * self._spacing, 6) > _SEPARATION
                for p in choices
            ):
                choices.append(point)
        return (
            ("observation", tuple(choices), reached)
            if choices
            else ("unknown", (), frozenset())
        )
