"""Bounded search from the last observed target position."""

from collections.abc import Callable, Iterator, Mapping, Sequence
from dataclasses import dataclass
from itertools import islice
from math import ceil, dist, hypot, isfinite
from typing import final, override

from robocell_sim.robot.implementations.following.corridor import Corridor
from robocell_sim.robot.implementations.following.floor import Floor
from robocell_sim.robot.implementations.following.wave import Wave
from robocell_sim.robot.interfaces.passages import (
    Candidates,
    Evidence,
    Survey,
    Surveying,
)
from robocell_sim.robot.interfaces.space import Cell, Space

_BUDGET = 12_000
_HORIZON = 6.0
_MOTION = 0.1
_OPENING = 0.3


@final
@dataclass(frozen=True)
class Passages(Surveying):
    """Survey known floor ahead of the observed entrance."""

    _cells: Sequence[int]
    _width: int
    _spacing: float

    @override
    def survey(self, start: Cell, trail: tuple[Cell, ...]) -> Survey:
        if (
            self._width <= 0
            or len(self._cells) % self._width
            or not (isfinite(self._spacing) and self._spacing > 0)
        ):
            error = "Passages require a rectangular grid and positive spacing"
            raise ValueError(error)
        floor = Floor(self._cells, self._width, self.entrance(start, trail))
        if floor.unknown(start) or not floor.clear(start, start):
            return (), (), "unknown" if floor.unknown(start) else "blocked", 0
        return self.inspect(floor, start)

    @override
    def inspect(self, floor: Space, start: Cell) -> Survey:
        walk = floor.reachable(start, ceil(_HORIZON / self._spacing))
        depths = dict(islice(walk, _BUDGET))
        if len(depths) == _BUDGET:
            return (), (), "limit", len(depths)
        edges, unknown = self.edges(floor, depths)
        arms = Wave(depths, self._spacing).arms()
        reason: Evidence = "unknown" if unknown else "closed"
        if edges or arms:
            reason = "frontier" if edges else "passage"
        return arms, edges, reason, len(depths)

    @override
    def entrance(self, start: Cell, trail: tuple[Cell, ...]) -> frozenset[int]:
        previous = next(
            (
                cell
                for cell in reversed(trail)
                if dist(start, cell) * self._spacing >= _MOTION
            ),
            start,
        )
        if previous == start:
            return frozenset()
        direction = start[0] - previous[0], start[1] - previous[1]
        length = hypot(*direction)
        corridor = Corridor(start, direction, length * self._spacing)
        step = self._spacing * length / max(map(abs, direction))
        return frozenset(
            index
            for sign in (-1, 1)
            for index in self.side(corridor, sign * step)
        )

    @override
    def edges(
        self, floor: Space, depths: Mapping[Cell, int]
    ) -> tuple[Candidates, bool]:
        boundary = {
            (x, y)
            for x, y in depths
            if any(
                floor.unknown(cell)
                for cell in ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1))
            )
        }
        area = frozenset(depths)
        groups = Wave(depths, self._spacing).groups(boundary)
        return tuple(
            (tuple(sorted(group)), area)
            for group in groups
            if len(group) * self._spacing >= _OPENING
        ), bool(boundary)

    @override
    def side(
        self, corridor: Callable[[float, float], Cell], step: float
    ) -> Iterator[int]:
        floor = Floor(self._cells, self._width)
        for offset in range(ceil(0.9 / abs(step)) + 1):
            point = corridor(-max(0.25, self._spacing * 2), offset * step)
            if floor.unknown(point) or not floor.clear(point, point):
                break
            yield point[1] * self._width + point[0]
