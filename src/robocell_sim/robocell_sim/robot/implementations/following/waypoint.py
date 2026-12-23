"""Clearance at a passage end or the edge of observed space."""

from collections.abc import Iterator
from dataclasses import dataclass
from functools import partial
from itertools import islice
from math import ceil, dist
from statistics import mean
from typing import final, override

from robocell_sim.robot.interfaces.destination import Destination
from robocell_sim.robot.interfaces.passages import Region
from robocell_sim.robot.interfaces.resolving import Cells
from robocell_sim.robot.interfaces.space import Cell

_NEAR = 0.65


@final
@dataclass(frozen=True)
class Waypoint(Destination):
    """Seek the clearest point near the middle of the visible opening."""

    _area: Region
    _spacing: float

    @override
    def choose(self, tips: Cells, *, frontier: bool) -> Cells:
        return tuple(islice(self.options(tips, frontier=frontier), 1))

    @override
    def options(self, tips: Cells, *, frontier: bool) -> Iterator[Cell]:
        middle = mean(x for x, _ in tips), mean(y for _, y in tips)
        distance = partial(dist, middle)
        nearby = sorted(
            (p for p in self._area if distance(p) * self._spacing <= _NEAR),
            key=distance,
        )
        minimum = ceil((0.19 if frontier else 0.05) / self._spacing)
        maximum = minimum if frontier else ceil(0.35 / self._spacing)
        return (
            point
            for radius in range(maximum, minimum - 1, -1)
            for point in nearby
            if self.fits(point, radius)
        )

    @override
    def fits(self, cell: Cell, radius: int) -> bool:
        x, y = cell
        return all(
            (column, row) in self._area
            for column in range(x - radius, x + radius + 1)
            for row in range(y - radius, y + radius + 1)
        )
