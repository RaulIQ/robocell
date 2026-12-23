"""Robot-side views of a partially observed corridor."""

from collections.abc import Iterator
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
_SEPARATION = 0.2
_HORIZON = 1.5
_SPAN = 0.1


@final
@dataclass(frozen=True)
class _Boundary:
    """Keep connected frontiers intact before selecting target-facing cells."""

    _cells: Region
    _facing: Region
    _known: Region = frozenset()

    def __iter__(self) -> Iterator[Cells]:
        """Trace diagonal steps on the edge of a visible region."""
        pending = set(self._cells)
        while pending:
            queue = {pending.pop()}
            group = set()
            while queue:
                group.update(queue)
                queue = pending.intersection(
                    (u, v)
                    for x, y in queue
                    for u, v in product(
                        range(x - 2, x + 3), range(y - 2, y + 3)
                    )
                    if max(abs(x - u), abs(y - v)) <= 1
                    or ((x + u) // 2, (y + v) // 2) in self._known
                )
                pending.difference_update(queue)
            yield tuple(sorted(group.intersection(self._facing)))


class _Visible(Protocol):
    """Test a local view of the forward boundary."""

    def along(self, point: Cell) -> int: ...
    def ahead(self, point: Cell, *, toward: bool = False) -> bool: ...
    def boundary(self, reached: Region) -> Cells: ...
    def focus(self, point: Cell, edges: Cells) -> Cells: ...
    def reserve(self, robot: Cell, reached: Region, edges: Cells) -> Cells: ...


@final
@dataclass(frozen=True)
class _Sight:
    """Require room for the camera to turn without losing the sightline."""

    _floor: Space
    _spacing: float
    _last: Cell

    def __call__(self, point: Cell) -> bool:
        radius = ceil(_SPAN / self._spacing)
        floor = self._floor
        return all(
            floor.clear((point[0] + x, point[1] + y), self._last)
            for x, y in product((-radius, radius), repeat=2)
        )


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
    def ahead(self, point: Cell, *, toward: bool = False) -> bool:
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
                and (not toward or dist(p, (x, y)) < dist(point, (x, y)))
                for p in neighbors
            )
        )

    @override
    def boundary(self, reached: Region) -> Cells:
        floor = self._floor
        boundary = frozenset(filter(self.ahead, reached))
        facing = frozenset(p for p in boundary if self.ahead(p, toward=True))
        openings = [
            cells
            for cells in _Boundary(boundary, facing)
            if (len(cells) - 1) * self._spacing >= _SPAN
            and any(
                self.focus(point, cells)
                for point in Waypoint(reached, self._spacing).options(
                    cells, frontier=True
                )
            )
        ]
        if len(openings) > 1 and self._spacing < _SPAN:
            connected = frozenset(
                point for group in openings for point in group
            )
            openings = list(_Boundary(connected, connected, reached))
        if len(openings) != 1:
            return ()
        edges = openings[0]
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
        if (
            not edges
            or last not in floor
            or (last not in reached and not floor.unknown(last))
        ):
            return ()
        limit = min(map(self.along, edges))
        sight = _Sight(floor, self._spacing, last)
        options = Waypoint(reached, self._spacing).options(edges, frontier=True)
        return tuple(
            point
            for point in options
            if self.along(point) > 0
            and self.along(robot) <= self.along(point)
            and (focus := self.focus(point, edges))
            and (
                sight(point)
                if floor.clear(point, last)
                else (
                    self.along(point) < limit
                    or (
                        self.along(robot) >= limit
                        and self.along(point) <= self.along(focus[0])
                    )
                )
            )
            and floor.clear(robot, point, known=True)
        )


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
        clear = tuple(filter(_Sight(floor, self._spacing, last), direct))
        reserve = (
            opening.reserve(self._robot, reached, edges)
            if not clear or floor.unknown(last)
            else ()
        )
        return (
            clear
            + reserve
            + tuple(p for p in direct if p not in clear)
            + indirect
        )

    @override
    def approach(self, trail: Cells, reached: Region) -> Cells:
        floor = self._floor
        last = trail[-1]
        axis = _Opening(floor, self._spacing, trail)
        depth = abs(last[0] - trail[0][0]) + abs(last[1] - trail[0][1])
        limit = axis.along(trail[0]) - ceil(0.19 / self._spacing) * depth
        return tuple(
            p
            for p in Waypoint(reached, self._spacing).options(
                (last,), frontier=True
            )
            if axis.along(self._robot) <= axis.along(p) <= limit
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

    @override
    def observe(
        self, trail: Cells, reached: Region, *, approach: bool = False
    ) -> Choice:
        choices: list[Cell] = []
        options = self.approach if approach else self.views
        for point in options(trail, reached):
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
