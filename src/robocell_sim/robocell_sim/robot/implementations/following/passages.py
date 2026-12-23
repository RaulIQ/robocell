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

    def __call__(self, section: Region, depth: float) -> bool:
        """Reject a short bypass around a local obstruction."""
        barrier = frozenset(y * self._width + x for x, y in section)
        floor = Floor(self._cells, self._width, barrier)
        start = self._axis(0, 0)
        if floor.unknown(start) or not floor.clear(start, start):
            return False
        behind = self._axis(
            -max(depth, self._spacing * 2) - 1.5 * self._spacing, 0
        )
        walk = floor.reachable(start, ceil(1.5 / self._spacing))
        return behind not in (cell for cell, _ in islice(walk, _BUDGET))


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
        entrance = self.entrance(start, trail)
        barrier = frozenset(y * self._width + x for x, y in entrance)
        floor = Floor(self._cells, self._width, barrier)
        if not entrance:
            return (
                (),
                (),
                "unknown" if floor.clear(start, start) else "blocked",
                0,
            )
        return self.inspect(floor, start, entrance)

    @override
    def inspect(self, floor: Space, start: Cell, entrance: Region) -> Survey:
        walk = floor.reachable(start, ceil(_HORIZON / self._spacing))
        depths = dict(islice(walk, _BUDGET))
        if len(depths) == _BUDGET:
            return (), (), "limit", len(depths)
        edges, unknown = self.edges(floor, depths)
        arms = Wave(depths, self._spacing, entrance).arms()
        reason: Evidence = "unknown" if unknown else "closed"
        if edges or arms:
            reason = "frontier" if edges else "passage"
        return arms, edges, reason, len(depths)

    @override
    def entrance(self, start: Cell, trail: tuple[Cell, ...]) -> Region:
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
        cut = _Cut(self._cells, self._width, self._spacing, corridor)
        sections = (
            (
                frozenset(
                    cell
                    for sign in (-1, 1)
                    for cell in self.side(corridor, sign * step, depth)
                ),
                depth,
            )
            for depth in (0.25, 0.6)
        )
        return min(
            (
                section
                for section, depth in sections
                if section and cut(section, depth)
            ),
            key=len,
            default=frozenset(),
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
