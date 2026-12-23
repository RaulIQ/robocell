"""Depth bands in a bounded walk over the current occupancy grid."""

from collections.abc import Iterator, Mapping
from dataclasses import dataclass
from math import ceil, dist
from typing import final, override

from robocell_sim.robot.interfaces.passages import Candidate, Candidates, Region
from robocell_sim.robot.interfaces.sections import Sections
from robocell_sim.robot.interfaces.space import Cell

_SIDES = ((-1, 0), (1, 0), (0, -1), (0, 1))
_BAND = 0.18
_WIDTH = 0.3
_PERSISTENCE = 0.7


@final
@dataclass(frozen=True)
class Wave(Sections):
    """Keep routes together while they still connect beyond a depth band."""

    _depths: Mapping[Cell, int]
    _spacing: float
    _entrance: Region = frozenset()

    @override
    def arms(self) -> Candidates:
        start = next(iter(self._depths))
        region = next(
            (group for group in self.groups(self.wide()) if start in group),
            frozenset(),
        )
        result: Candidates = ()
        for level in self.splits(region):
            beyond = {cell for cell in region if self._depths[cell] >= level}
            arms = tuple(
                group
                for group in self.groups(beyond)
                if (max(map(self._depths.__getitem__, group)) - level)
                * self._spacing
                >= _PERSISTENCE
                and any(
                    all(
                        dist(point, entry) * self._spacing >= _PERSISTENCE
                        for entry in self._entrance
                    )
                    for point in group
                )
            )
            if len(arms) > 1:
                return tuple(
                    self.branch(group, region.difference(beyond))
                    for group in arms
                )
            if not level:
                result = tuple(
                    self.branch(group, frozenset()) for group in arms
                )
        return result

    @override
    def branch(self, group: Region, earlier: Region) -> Candidate:
        area = set(group)
        for x, y in sorted(earlier, key=self._depths.__getitem__, reverse=True):
            if any((x + dx, y + dy) in area for dx, dy in _SIDES):
                area.add((x, y))
        end = max(map(self._depths.__getitem__, group))
        tips = tuple(
            sorted(
                cell
                for cell in group
                if (end - self._depths[cell]) * self._spacing <= _BAND
            )
        )
        return tips, frozenset(area)

    @override
    def wide(self) -> Region:
        radius = max(0, ceil((_WIDTH / self._spacing - 1) / 2))
        if (2 * radius + 1) ** 2 > len(self._depths):
            return frozenset()
        offsets = range(-radius, radius + 1)
        rows = {
            (x, y)
            for x, y in self._depths
            if all((x + dx, y) in self._depths for dx in offsets)
        }
        return frozenset(
            (x, y)
            for x, y in self._depths
            if self._depths[x, y] <= 2 * radius
            or all((x, y + dy) in rows for dy in offsets)
        )

    @override
    def splits(self, region: Region) -> Iterator[int]:
        stride = max(2, ceil(0.20 / self._spacing))
        bands: dict[int, set[Cell]] = {}
        for cell in region:
            level = self._depths[cell] // stride * stride
            bands.setdefault(level, set()).add(cell)
        for level in sorted(bands):
            if not level or len(tuple(self.groups(bands[level]))) > 1:
                yield level

    @override
    def groups(self, cells: Region | set[Cell]) -> Iterator[Region]:
        cells = set(cells)
        while cells:
            queue = {cells.pop()}
            group: set[Cell] = set()
            while queue:
                group.update(queue)
                queue = cells.intersection(
                    (x + dx, y + dy) for x, y in queue for dx, dy in _SIDES
                )
                cells.difference_update(queue)
            yield frozenset(group)
