"""Resolve recorded sightings against a single live map snapshot."""

from dataclasses import dataclass
from math import isfinite
from typing import final, override

from robocell_algorithms.following.motion import Motion
from robocell_algorithms.following.route import Route as Selection
from robocell_algorithms.interfaces.resolving import Cells, Choice
from robocell_core.searching import History, Point
from robocell_core.space import Cell

from robocell_sim.ros.implementations.pose.grid import Grid
from robocell_sim.ros.interfaces.coordinates import Coordinates
from robocell_sim.ros.interfaces.mapping import Mapping, Route
from robocell_sim.ros.messages import OccupancyGrid


@final
@dataclass(frozen=True)
class Mapped(Mapping):
    """Keep the incoming trail and the route in the same frame."""

    _grid: OccupancyGrid
    _frame: Coordinates

    @override
    def resolve(self, history: History, robot: Point) -> Route:
        grid = Grid(self._grid)
        transformed = tuple(
            self._frame.forward(point)
            for _, point in Motion(history).continuous()
        )
        if not self.aligned() or not all(
            isfinite(value)
            for point in (*transformed, robot)
            for value in point
        ):
            return "unknown", (), frozenset()
        trail = tuple(map(grid.cell, transformed))
        reason, points, area = self.route(trail, grid.cell(robot))
        return reason, tuple(map(grid.center, points)), area

    @override
    def route(self, trail: Cells, robot: Cell) -> Choice:
        info = self._grid.info
        return Selection(
            self._grid.data, info.width, info.resolution, Grid(self._grid).cell
        ).resolve(trail, robot)

    @override
    def aligned(self) -> bool:
        info = self._grid.info
        q = info.origin.orientation
        point = info.origin.position
        return (
            self._grid.header.frame_id == "map"
            and info.width > 0
            and info.height > 0
            and len(self._grid.data) == info.width * info.height
            and info.resolution > 0
            and all(map(isfinite, (point.x, point.y, info.resolution)))
            and (q.x, q.y, q.z, abs(q.w)) == (0.0, 0.0, 0.0, 1.0)
        )
