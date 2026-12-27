"""Clearance for a metric path inside a selected passage."""

from collections import deque
from collections.abc import Callable, Iterator
from dataclasses import dataclass
from itertools import pairwise, product, starmap
from math import ceil, dist, isfinite
from typing import Protocol, final, override

from robocell_sim.robot.interfaces.searching import Point, Trail
from robocell_sim.robot.interfaces.space import Cell, Space

_MARGIN = 0.05
_LIMIT = 12_000


class _Traversable(Protocol):
    """Check proposed motion against one snapshot of known space."""

    def route(
        self, start: Point, end: Point, center: Callable[[Cell], Point]
    ) -> Trail: ...
    def permits(self, point: Point) -> bool: ...
    def contains(self, path: Trail) -> bool: ...
    def samples(self, start: Point, end: Point) -> Iterator[Cell]: ...
    def safe(self, cell: Cell) -> bool: ...


@final
@dataclass(frozen=True)
class Clearance(_Traversable):
    """Require the path to remain inside the selected arm with a free margin."""

    _floor: Space
    _cell: Callable[[Point], Cell]
    _spacing: float
    _area: frozenset[Cell]

    @override
    def route(
        self, start: Point, end: Point, center: Callable[[Cell], Point]
    ) -> Trail:
        if not self.permits(start) or not self.permits(end):
            return ()
        first, last = self._cell(start), self._cell(end)
        parents = _Walk(self.safe)(first, last)
        point = parents.get(last, first)
        reverse = []
        while point != first:
            reverse.append(center(point))
            point = parents[point]
        path = (start, *reversed(reverse), end)
        return path if last in parents and self.contains(path) else ()

    @override
    def permits(self, point: Point) -> bool:
        return all(map(isfinite, point)) and self.safe(self._cell(point))

    @override
    def contains(self, path: Trail) -> bool:
        if not path or not all(map(self.permits, path)):
            return False
        segments = tuple(pairwise(path))
        return sum(starmap(dist, segments)) <= _LIMIT * self._spacing and all(
            self.safe(cell) for a, b in segments for cell in self.samples(a, b)
        )

    @override
    def samples(self, start: Point, end: Point) -> Iterator[Cell]:
        steps = ceil(dist(start, end) / self._spacing)
        x, y = start
        previous = self._cell(start)
        for index in range(1, steps + 1):
            current = self._cell(
                (
                    x + (end[0] - x) * index / steps,
                    y + (end[1] - y) * index / steps,
                )
            )
            if previous != current:
                yield from product(
                    {previous[0], current[0]}, {previous[1], current[1]}
                )
            previous = current

    @override
    def safe(self, cell: Cell) -> bool:
        radius = ceil(_MARGIN / self._spacing)
        if cell not in self._area or (2 * radius + 1) ** 2 > _LIMIT:
            return False
        visible = self._floor.clear
        return all(
            not self._floor.unknown(point) and visible(point, point)
            for point in product(
                range(cell[0] - radius, cell[0] + radius + 1),
                range(cell[1] - radius, cell[1] + radius + 1),
            )
        )


@final
@dataclass(frozen=True)
class _Walk:
    """Keep predecessors only after the passage and margin are known."""

    _safe: Callable[[Cell], bool]

    def __call__(self, first: Cell, last: Cell) -> dict[Cell, Cell]:
        queue = deque([first])
        parents = {first: first}
        while queue and last not in parents and len(parents) < _LIMIT:
            x, y = queue.popleft()
            adjacent = ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1))
            for cell in (
                p for p in adjacent if p not in parents and self._safe(p)
            ):
                parents[cell] = x, y
                queue.append(cell)
        return parents
