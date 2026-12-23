"""Resolve recorded sightings against a single live map snapshot."""

from dataclasses import dataclass
from math import isfinite
from typing import final, override

from robocell_sim.robot.implementations.detection.recent import OBSERVATION
from robocell_sim.robot.implementations.following.junction import Junction
from robocell_sim.robot.interfaces.searching import History, Point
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
        info = self._grid.info
        grid = Grid(self._grid)
        start = 0
        for index in range(1, len(history)):
            if (
                not 0
                < history[index][0] - history[index - 1][0]
                <= OBSERVATION[-1]
            ):
                start = index
        transformed = tuple(
            self._frame.forward(point) for _, point in history[start:]
        )
        if not self.aligned() or not all(
            isfinite(value)
            for point in (*transformed, robot)
            for value in point
        ):
            return "unknown", (), frozenset()
        trail = tuple(map(grid.cell, transformed))
        reason, points, area = Junction(
            self._grid.data, info.width, info.resolution, grid.cell(robot)
        ).resolve(trail)
        return reason, tuple(map(grid.center, points)), area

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
