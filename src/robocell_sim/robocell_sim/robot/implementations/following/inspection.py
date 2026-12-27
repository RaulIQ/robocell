"""Local views of missing forward geometry."""

from collections.abc import Iterator
from dataclasses import dataclass
from itertools import product
from math import atan2, ceil, cos, dist, remainder, sin, tau
from typing import final

from robocell_sim.robot.implementations.following.floor import Floor
from robocell_sim.robot.implementations.following.lookout import (
    Lookout,
    _DepthView,
    _Opening,
)
from robocell_sim.robot.implementations.following.waypoint import Waypoint
from robocell_sim.robot.interfaces.forecasting import Goal
from robocell_sim.robot.interfaces.passages import Region
from robocell_sim.robot.interfaces.recovering import Snapshot, Travel
from robocell_sim.robot.interfaces.resolving import Cells
from robocell_sim.robot.interfaces.searching import Point
from robocell_sim.robot.interfaces.space import Cell, Space

_SEPARATION = 0.200001
_TURN = 0.25
_MINIMUM = 0.55
_MAXIMUM = 3.0
_SAMPLES = 3
_SPAN = 0.1
_STEP = 0.60
_JITTER = 0.01


@final
@dataclass(frozen=True)
class _Exposure:
    """Count sampled edges in view from a feasible camera pose."""

    _floor: Space
    _spacing: float
    _edges: Cells
    _heading: float

    def __call__(
        self, point: Cell, tip: Cell, travel: float
    ) -> tuple[float, float]:
        yaw = atan2(tip[1] - point[1], tip[0] - point[0])
        turn = abs(remainder(yaw - self._heading, tau))
        seconds = travel / 0.26 + turn / 1.5
        if travel < _SEPARATION and turn < _TURN:
            return 0.0, seconds
        sees = _DepthView(self._floor, self._spacing, point, tip)
        count = sum(
            sees(((edge,),))
            for edge in self._edges
            if _MINIMUM <= dist(point, edge) * self._spacing <= _MAXIMUM
        )
        return (count / (1 + seconds) if count >= _SAMPLES else 0.0), seconds


@final
@dataclass(frozen=True)
class _Vantage:
    """Keep local camera moves on known floor behind the sighting."""

    _mapping: Snapshot
    _travel: Travel
    _limit: tuple[float, Point, bool]
    _area: Region

    def __iter__(self) -> Iterator[Point]:
        scene, robot, _ = self._mapping
        spacing, cell = scene[0][2], scene[1][2]
        distance, last, rotate = self._limit
        floor = Floor(*scene[0][:2])
        yaw = atan2(last[1] - robot[1], last[0] - robot[0])
        prior = self._travel[1]
        pivot = (
            prior[0]
            if prior
            and dist(prior[0], robot) < _JITTER
            and cell(prior[0]) == cell(robot)
            else robot
        )
        options = (
            *(
                (prior[0],)
                if prior
                and dist(prior[0], last) + dist(prior[0], robot)
                <= dist(robot, last) + _SPAN
                and dist(prior[0], robot) <= _STEP
                else ()
            ),
            pivot,
            *(
                (robot[0] + step * cos(yaw), robot[1] + step * sin(yaw))
                for step in (0.30, 0.60)
                if step < dist(robot, last)
            ),
        )
        for point in (pivot,) if rotate else options:
            if (
                dist(point, last) >= distance
                and all(dist(point, p) > _SEPARATION for p in self._travel[2])
                and Waypoint(self._area, spacing).fits(
                    cell(point), ceil(0.19 / spacing)
                )
                and floor.clear(cell(robot), cell(point), known=True)
            ):
                yield point


@final
@dataclass(frozen=True)
class Inspection:
    """Seek a view of missing forward geometry without choosing a branch."""

    _mapping: Snapshot
    _travel: Travel
    _distance: float
    _seconds: float

    def __call__(self, axis: tuple[Point, Point], *, rotate: bool) -> Goal:
        """Select a safe position and orientation within the remaining time."""
        scene, robot, base = self._mapping
        spacing, cell = scene[0][2], scene[1][2]
        floor = Floor(*scene[0][:2])
        trail = cell(axis[0]), cell(axis[1])
        reached = Lookout(floor, spacing, cell(robot)).reached()
        edges = sorted(filter(_Opening(floor, spacing, trail).ahead, reached))
        if len(edges) < _SAMPLES or dist(*trail) * spacing < _SPAN:
            return ()
        dx, dy = base((robot[0] + 1, robot[1]))
        exposure = _Exposure(
            floor,
            spacing,
            tuple(edges[:: ceil(len(edges) / 24)]),
            -atan2(dy, dx),
        )
        return _Aim(self._mapping, self._seconds, exposure)(
            _Vantage(
                self._mapping,
                self._travel,
                (self._distance, axis[1], rotate),
                reached,
            ),
            (edges[0], edges[len(edges) // 2], edges[-1]),
        )


@final
@dataclass(frozen=True)
class _Aim:
    """Prefer the most visible boundary per second within the loss budget."""

    _mapping: Snapshot
    _seconds: float
    _exposure: _Exposure

    def __call__(self, options: _Vantage, tips: Cells) -> Goal:
        scene, robot, _ = self._mapping
        cell = scene[1][2]
        best = 0.0
        goal: Goal = ()
        for point, tip in product(options, tips):
            position = cell(point)
            score, cost = self._exposure(position, tip, dist(point, robot))
            if score > best and cost < self._seconds:
                best = score
                goal = point, atan2(tip[1] - position[1], tip[0] - position[0])
        return goal
