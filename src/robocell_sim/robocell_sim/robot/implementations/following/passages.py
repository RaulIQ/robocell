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
    Region,
    Survey,
    Surveying,
    Walk,
)
from robocell_sim.robot.interfaces.space import Cell, Space

_BUDGET = 12_000
_HORIZON = 6.0
_MOTION = 0.1
_OPENING = 0.3


@final
@dataclass(frozen=True)
class _Cut:
    """An entrance must separate the sighting from the floor just behind it."""

    _cells: Sequence[int]
    _width: int
    _spacing: float
    _axis: Callable[[float, float], Cell]

    def __call__(self, section: Region, depth: float, budget: int) -> Walk:
        """Stop on reaching the strip behind a candidate entrance."""
        barrier = frozenset(y * self._width + x for x, y in section)
        floor = Floor(self._cells, self._width, barrier)
        reach = min(_BUDGET, ceil(_OPENING / (2 * self._spacing)))
        behind = frozenset(
            self._axis(
                -max(depth, self._spacing * 2) - 1.5 * self._spacing,
                i * self._spacing,
            )
            for i in range(-reach, reach + 1)
        )
        walk = floor.reachable(self._axis(0, 0), ceil(_HORIZON / self._spacing))
        depths = {}
        for point, steps in islice(walk, budget):
            depths[point] = steps
            if point in behind:
                return frozenset(), {}, len(depths)
        return section, depths, len(depths)


@final
@dataclass(frozen=True)
class _Attempts:
    """Prefer the narrowest entrance which cannot be bypassed."""

    _cut: _Cut

    def __call__(self, sections: Mapping[float, Region]) -> Walk:
        """Count visits across attempts and retain the accepted walk."""
        visited = 0
        for _, depth in sorted(
            (len(cells), d) for d, cells in sections.items() if cells
        ):
            entrance, depths, count = self._cut(
                sections[depth], depth, _BUDGET - visited
            )
            visited += count
            if visited == _BUDGET:
                break
            if entrance:
                return entrance, depths, visited
        return frozenset(), {}, visited


@final
@dataclass(frozen=True)
class Passages(Surveying):
    """Survey known floor ahead of the observed entrance."""

    _cells: Sequence[int]
    _width: int
    _spacing: float

    @override
    def survey(self, start: Cell, trail: tuple[Cell, ...]) -> Survey:
        entrance, depths, visited = self.walk(start, trail)
        floor = Floor(self._cells, self._width)
        reason: Evidence = "unknown" if floor.clear(start, start) else "blocked"
        if not entrance:
            return (), (), "limit" if visited == _BUDGET else reason, visited
        edges, unknown = self.edges(floor, depths)
        arms = Wave(depths, self._spacing, entrance).arms()
        reason = "unknown" if unknown else "closed"
        if edges or arms:
            reason = "frontier" if edges else "passage"
        return arms, edges, reason, visited

    @override
    def entrance(self, start: Cell, trail: tuple[Cell, ...]) -> Region:
        return self.walk(start, trail)[0]

    @override
    def walk(self, start: Cell, trail: tuple[Cell, ...]) -> Walk:
        if (
            self._width <= 0
            or len(self._cells) % self._width
            or not (isfinite(self._spacing) and self._spacing > 0)
        ):
            error = "Passages require a rectangular grid and positive spacing"
            raise ValueError(error)
        floor = Floor(self._cells, self._width)
        previous = next(
            (
                cell
                for cell in reversed(trail)
                if dist(start, cell) * self._spacing >= _MOTION
            ),
            start,
        )
        if (
            previous == start
            or floor.unknown(start)
            or not floor.clear(start, start)
        ):
            return frozenset(), {}, 0
        direction = start[0] - previous[0], start[1] - previous[1]
        length = hypot(*direction)
        corridor = Corridor(start, direction, length * self._spacing)
        step = self._spacing * length / max(map(abs, direction))
        return _Attempts(
            _Cut(self._cells, self._width, self._spacing, corridor)
        )(
            {
                depth: frozenset(
                    cell
                    for sign in (-1, 1)
                    for cell in self.side(corridor, sign * step, depth)
                )
                for depth in (0.25, 0.6)
            }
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
        self,
        corridor: Callable[[float, float], Cell],
        step: float,
        depth: float,
    ) -> Iterator[Cell]:
        floor = Floor(self._cells, self._width)
        for offset in range(ceil(_HORIZON / abs(step)) + 1):
            point = corridor(-max(depth, self._spacing * 2), offset * step)
            if floor.unknown(point) or not floor.clear(point, point):
                break
            yield point
