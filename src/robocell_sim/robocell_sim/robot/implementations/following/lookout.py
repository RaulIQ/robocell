"""Robot-side views of a partially observed corridor."""

from collections.abc import Iterable, Iterator
from dataclasses import dataclass
from functools import partial
from itertools import islice, product
from math import ceil, dist, sqrt
from statistics import mean
from typing import Protocol, final, override

from robocell_sim.robot.implementations.following.waypoint import Waypoint
from robocell_sim.robot.interfaces.overlooking import Overlooking
from robocell_sim.robot.interfaces.passages import Region
from robocell_sim.robot.interfaces.resolving import Cells, Choice
from robocell_sim.robot.interfaces.space import Cell, Space

_INSCRIBED = 0.134
_SEPARATION = 0.200001
_BUDGET = 12_000
_SIDES = ((-1, 0), (1, 0), (0, -1), (0, 1))
_HORIZON = 1.5
_SPAN = 0.1


@final
@dataclass(frozen=True)
class _Components:
    """Group neighboring cells without crossing missing floor."""

    _cells: Region
    _steps: Cells

    def __iter__(self) -> Iterator[Region]:
        """Permit diagonal adjacency only on the edge of a visible region."""
        pending = set(self._cells)
        while pending:
            queue = {pending.pop()}
            group = set()
            while queue:
                group.update(queue)
                queue = pending.intersection(
                    (x + dx, y + dy) for x, y in queue for dx, dy in self._steps
                )
                pending.difference_update(queue)
            yield frozenset(group)


class _Visible(Protocol):
    """Test a local view of the forward boundary."""

    def along(self, point: Cell) -> int: ...
    def ahead(self, point: Cell) -> bool: ...
    def boundary(self, reached: Region) -> Cells: ...
    def focus(self, point: Cell, edges: Cells) -> Cells: ...
    def reserve(self, robot: Cell, reached: Region, edges: Cells) -> Cells: ...


@final
@dataclass(frozen=True)
class _Opening(_Visible):
    """Locate a visible opening without committing to a route into it."""

    _floor: Space
    _spacing: float
    _trail: Cells

    @override
    def along(self, point: Cell) -> int:
        x, y = self._trail[-1]
        return (point[0] - x) * (x - self._trail[0][0]) + (point[1] - y) * (
            y - self._trail[0][1]
        )

    @override
    def ahead(self, point: Cell) -> bool:
        x, y = self._trail[-1]
        dx, dy = x - self._trail[0][0], y - self._trail[0][1]
        u, v = point
        neighbors = ((u + 1, v), (u - 1, v), (u, v + 1), (u, v - 1))
        return (
            self.along(point) > 0
            and self.along(point)
            >= abs((point[0] - x) * dy - (point[1] - y) * dx)
            and dist(point, (x, y)) * self._spacing <= _HORIZON
            and any(
                p in self._floor
                and self._floor.unknown(p)
                and dist(p, (x, y)) < dist(point, (x, y))
                for p in neighbors
            )
        )

    @override
    def boundary(self, reached: Region) -> Cells:
        floor = self._floor
        groups = _Components(
            frozenset(filter(self.ahead, reached)),
            tuple(product(range(-1, 2), range(-1, 2))),
        )
        openings = [
            cells
            for cells in groups
            if (len(cells) - 1) * self._spacing >= _SPAN
        ]
        if len(openings) != 1:
            return ()
        edges = tuple(sorted(openings[0]))
        return (
            edges if any(floor.clear(p, self._trail[-1]) for p in edges) else ()
        )

    @override
    def focus(self, point: Cell, edges: Cells) -> Cells:
        floor = self._floor
        visible = tuple(
            edge for edge in edges if floor.clear(point, edge, known=True)
        )
        if not visible:
            return ()
        centre = mean(x for x, _ in visible), mean(y for _, y in visible)
        return (min(visible, key=partial(dist, centre)),)

    @override
    def reserve(self, robot: Cell, reached: Region, edges: Cells) -> Cells:
        floor = self._floor
        last = self._trail[-1]
        if not edges or last not in floor or not floor.unknown(last):
            return ()
        limit = min(map(self.along, edges))
        options = Waypoint(reached, self._spacing).options(edges, frontier=True)
        return tuple(
            point
            for point in options
            if 0 < self.along(point) < limit
            and self.along(robot) <= self.along(point)
            and not floor.clear(point, last)
            and floor.clear(robot, point, known=True)
            and self.focus(point, edges)
        )


@final
@dataclass(frozen=True)
class _Approach:
    """Keep the full footprint before the observed entrance."""

    _floor: Space
    _spacing: float
    _robot: Cell
    _trail: Cells

    def __call__(self, points: Iterable[Cell]) -> Iterator[Cell]:
        """Require known sightlines to the observation and the capture."""
        trail = self._trail
        floor = self._floor
        last = trail[-1]
        axis = _Opening(floor, self._spacing, trail)
        depth = abs(last[0] - trail[0][0]) + abs(last[1] - trail[0][1])
        limit = axis.along(trail[0]) - ceil(0.19 / self._spacing) * depth
        return (
            p
            for p in points
            if dist(p, last) * self._spacing <= _HORIZON
            and axis.along(self._robot) <= axis.along(p) <= limit
            and (
                p == self._robot
                or (
                    dist(p, last) < dist(self._robot, last)
                    and dist(p, trail[0]) < dist(self._robot, trail[0])
                )
            )
            and floor.clear(p, last, known=True)
            and floor.clear(self._robot, p, known=True)
        )


@final
@dataclass(frozen=True)
class _Separated:
    """Keep alternatives beyond the radius retired by a single refusal."""

    _spacing: float

    def __call__(self, points: Iterable[Cell]) -> Iterator[Cell]:
        """Offer distinct positions in their original order."""
        choices: list[Cell] = []
        for point in points:
            if all(
                dist(point, p) * self._spacing > _SEPARATION for p in choices
            ):
                choices.append(point)
                yield point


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
        area = frozenset(cell for cell, _ in islice(walk, _BUDGET))
        return area if area.issuperset(seeds) else frozenset()

    @override
    def focus(self, point: Cell, trail: Cells, reached: Region) -> Cells:
        opening = _Opening(self._floor, self._spacing, trail)
        return opening.focus(point, opening.boundary(reached))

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
        opening = _Opening(floor, self._spacing, trail)
        edges = opening.boundary(reached)
        indirect = tuple(
            p
            for p in nearby
            if p not in direct
            and opening.along(self._robot) <= opening.along(p)
            and opening.focus(p, edges)
        )
        return direct + indirect + opening.reserve(self._robot, reached, edges)

    @override
    def reserve(self, trail: Cells, reached: Region) -> Cells:
        if (
            not trail
            or dist(trail[0], trail[-1]) * self._spacing < _SPAN
            or len(reached) > _BUDGET
        ):
            return ()
        footprint = Waypoint(reached, self._spacing)
        radius = ceil(0.19 / self._spacing)
        centres = frozenset(p for p in reached if footprint.fits(p, radius))
        connected = next(
            (
                group
                for group in _Components(centres, _SIDES)
                if self._robot in group
            ),
            frozenset(),
        )
        options = sorted(connected, key=partial(dist, trail[-1]))
        views = _Approach(self._floor, self._spacing, self._robot, trail)(
            options
        )
        return tuple(islice(_Separated(self._spacing)(views), 3))

    @override
    def observe(
        self, trail: Cells, reached: Region, *, approach: bool = False
    ) -> Choice:
        options: Iterable[Cell]
        if approach:
            options = _Approach(self._floor, self._spacing, self._robot, trail)(
                Waypoint(reached, self._spacing).options(
                    (trail[-1],), frontier=True
                )
            )
        else:
            options = self.views(trail, reached)
        choices = tuple(_Separated(self._spacing)(options))
        return (
            ("observation", choices, reached)
            if choices
            else ("unknown", (), frozenset())
        )
