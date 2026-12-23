"""Robot-side views of a partially observed corridor."""

from collections.abc import Iterator
from dataclasses import dataclass
from functools import partial
from itertools import chain, islice, product
from math import (
    atan,
    atan2,
    ceil,
    cos,
    dist,
    radians,
    remainder,
    sin,
    sqrt,
    tan,
    tau,
)
from statistics import mean
from typing import Protocol, final, override

from robocell_sim.robot.implementations.following.waypoint import Waypoint
from robocell_sim.robot.interfaces.overlooking import Overlooking
from robocell_sim.robot.interfaces.passages import Region
from robocell_sim.robot.interfaces.resolving import Cells, Choice, Reason
from robocell_sim.robot.interfaces.space import Cell, Space

_INSCRIBED = 0.134
_SEPARATION = 0.2
_HORIZON = 1.5
_SPAN = 0.1
_DEPTH_ANGLE = atan(16 * tan(radians(20)) / 9)
_Openings = tuple[Cells, ...]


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
    def ahead(
        self,
        point: Cell,
        *,
        toward: bool = False,
        before: Cell | tuple[()] = (),
    ) -> bool: ...
    def boundary(
        self, reached: Region, *, before: Cell | tuple[()] = ()
    ) -> _Openings: ...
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
class _DepthView:
    """Check all openings against the displaced depth camera's field of view."""

    _floor: Space
    _spacing: float
    _point: Cell
    _heading: Cell

    def __call__(self, groups: _Openings) -> bool:
        x, y = self._point
        yaw = atan2(self._heading[1] - y, self._heading[0] - x)
        east = x + (0.076 * cos(yaw) + 0.015 * sin(yaw)) / self._spacing
        north = y + (0.076 * sin(yaw) - 0.015 * cos(yaw)) / self._spacing
        floor = self._floor
        return all(
            any(
                floor.clear((round(east), round(north)), (u, v), known=True)
                and abs(remainder(atan2(v - north, u - east) - yaw, tau))
                <= _DEPTH_ANGLE
                for u, v in group
            )
            for group in groups
        )


class _Survey(Protocol):
    """Find a common observation while keeping separate openings unresolved."""

    def focus(self, point: Cell) -> Cells: ...
    def approach(
        self, axis: _Visible, robot: Cell, reached: Region
    ) -> Cells: ...
    def __call__(
        self, axis: _Visible, robot: Cell, reached: Region
    ) -> Cells: ...


@final
@dataclass(frozen=True)
class _Shared(_Survey):
    """Stay before every opening and face a view of all of them."""

    _floor: Space
    _spacing: float
    _groups: _Openings
    _capture: Cell | tuple[()] = ()

    @override
    def focus(self, point: Cell) -> Cells:
        floor = self._floor
        if (
            self._capture
            and floor.clear(point, self._capture)
            and _DepthView(floor, self._spacing, point, self._capture)(
                self._groups
            )
        ):
            return (self._capture,)
        edges = tuple(chain.from_iterable(self._groups))
        centre = mean(x for x, _ in edges), mean(y for _, y in edges)
        return tuple(
            islice(
                (
                    edge
                    for edge in sorted(edges, key=partial(dist, centre))
                    if _DepthView(self._floor, self._spacing, point, edge)(
                        self._groups
                    )
                ),
                1,
            )
        )

    @override
    def approach(self, axis: _Visible, robot: Cell, reached: Region) -> Cells:
        """Face the missing capture through a single near opening."""
        last = self._capture
        floor = self._floor
        if not last or len(self._groups) != 1:
            return ()
        edges = self._groups[0]
        return tuple(
            p
            for p in axis.reserve(robot, reached, edges)
            if axis.along(p) < 0
            and floor.clear(p, last)
            and _DepthView(floor, self._spacing, p, last)(self._groups)
        )

    @override
    def __call__(self, axis: _Visible, robot: Cell, reached: Region) -> Cells:
        limit, first = min(
            (min(map(axis.along, group)), group) for group in self._groups
        )
        radius = ceil(0.19 / self._spacing)
        floor = self._floor
        return tuple(
            p
            for p in Waypoint(reached, self._spacing).options(
                first, frontier=True
            )
            if axis.along(robot) <= axis.along(p)
            and all(
                axis.along((p[0] + x, p[1] + y)) < limit
                for x, y in product((-radius, radius), repeat=2)
            )
            and floor.clear(robot, p, known=True)
            and self.focus(p)
        )


@final
@dataclass(frozen=True)
class _Viewpoints:
    """Prefer a common view of the missing capture and the onward route."""

    _floor: Space
    _spacing: float
    _robot: Cell

    def __call__(
        self,
        opening: _Visible,
        reached: Region,
        last: Cell,
        *,
        nearby: bool = False,
    ) -> tuple[_Openings, _Shared, Cells]:
        floor = self._floor
        groups = opening.boundary(reached)
        near = (
            opening.boundary(reached, before=self._robot)
            if groups and floor.unknown(last)
            else ()
        )
        if near:
            view = _Shared(floor, self._spacing, near + groups, last)
            if points := view(opening, self._robot, reached):
                return near + groups, view, points
        if not groups and not nearby:
            groups = opening.boundary(reached, before=self._robot)
        view = _Shared(floor, self._spacing, groups)
        return (
            groups,
            view,
            view(opening, self._robot, reached)
            if len(groups) > 1
            else _Shared(floor, self._spacing, near, last).approach(
                opening, self._robot, reached
            ),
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
    def ahead(
        self,
        point: Cell,
        *,
        toward: bool = False,
        before: Cell | tuple[()] = (),
    ) -> bool:
        x, y = self._trail[-1]
        dx, dy = x - self._trail[0][0], y - self._trail[0][1]
        u, v = point
        neighbors = ((u + 1, v), (u - 1, v), (u, v + 1), (u, v - 1))
        floor = self._floor
        return (
            (
                self.along(before) <= self.along(point) < 0
                and dist(point, (x, y)) < dist(before, (x, y))
                if before
                else self.along(point) > 0
                and self.along(point)
                >= abs((point[0] - x) * dy - (point[1] - y) * dx)
            )
            and dist(point, (x, y)) * self._spacing <= _HORIZON
            and any(
                p in floor
                and floor.unknown(p)
                and (not toward or dist(p, (x, y)) < dist(point, (x, y)))
                for p in neighbors
            )
            and (not before or floor.clear(point, (x, y)))
        )

    @override
    def boundary(
        self, reached: Region, *, before: Cell | tuple[()] = ()
    ) -> _Openings:
        floor = self._floor
        boundary = frozenset(
            filter(partial(self.ahead, before=before), reached)
        )
        facing = frozenset(
            p for p in boundary if self.ahead(p, toward=True, before=before)
        )
        if before:
            last = self._trail[-1]
            facing = frozenset(
                edge
                for edge in facing
                if any(
                    self.along(before) <= self.along(p)
                    and dist(p, last) < dist(before, last)
                    and floor.clear(before, p, known=True)
                    and floor.clear(p, edge, known=True)
                    for p in Waypoint(reached, self._spacing).options(
                        (edge,), frontier=True
                    )
                )
            )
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
        return (
            tuple(openings)
            if any(
                floor.clear(p, self._trail[-1])
                for group in openings
                for p in group
            )
            else ()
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
            if self.along(robot) <= self.along(point)
            and (focus := self.focus(point, edges))
            and (
                dist(point, last) < dist(robot, last)
                if limit < 0
                else self.along(point) > 0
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
    def focus(
        self,
        point: Cell,
        trail: Cells,
        reached: Region,
        *,
        shared: bool = False,
    ) -> Cells:
        opening = _Opening(self._floor, self._spacing, trail)
        if shared:
            _, view, points = _Viewpoints(
                self._floor, self._spacing, self._robot
            )(opening, reached, trail[-1])
            return view.focus(point) if point in points else ()
        floor = self._floor
        groups = opening.boundary(reached) or opening.boundary(
            reached, before=self._robot
        )
        return (
            (trail[-1],)
            if floor.clear(point, trail[-1])
            else opening.focus(point, groups[0] if len(groups) == 1 else ())
        )

    @override
    def views(self, trail: Cells, reached: Region) -> tuple[Reason, Cells]:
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
        groups, _, points = _Viewpoints(floor, self._spacing, self._robot)(
            opening, reached, last, nearby=bool(nearby)
        )
        if len(groups) > 1:
            return "shared", points
        edges = groups[0] if groups else ()
        indirect = tuple(
            p
            for p in nearby
            if p not in direct
            and opening.along(self._robot) <= opening.along(p)
            and opening.focus(p, edges)
        )
        clear = tuple(filter(_Sight(floor, self._spacing, last), direct))
        return "observation", (
            points
            + clear
            + (
                opening.reserve(self._robot, reached, edges)
                if not clear or floor.unknown(last)
                else ()
            )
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
        for anchor in (last, trail[0]):
            points = tuple(
                p
                for p in Waypoint(reached, self._spacing).options(
                    (anchor,), frontier=True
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
            if points:
                return points
        return ()

    @override
    def observe(
        self, trail: Cells, reached: Region, *, approach: bool = False
    ) -> Choice:
        choices: list[Cell] = []
        reason: Reason
        reason, options = (
            ("observation", self.approach(trail, reached))
            if approach
            else self.views(trail, reached)
        )
        for point in options:
            if all(
                round(dist(point, p) * self._spacing, 6) > _SEPARATION
                for p in choices
            ):
                choices.append(point)
        return (
            (reason, tuple(choices), reached)
            if choices
            else ("unknown", (), frozenset())
        )
