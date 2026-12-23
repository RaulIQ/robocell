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
        if (
            self._grid.header.frame_id != "map"
            or not info.resolution > 0
            or not isfinite(info.resolution)
        ):
            return "unknown", (), frozenset()
        grid = Grid(self._grid)
        start = 0
        for index in range(1, len(history)):
            if (
                not 0
                < history[index][0] - history[index - 1][0]
                <= OBSERVATION[-1]
            ):
                start = index
        trail = tuple(
            grid.cell(self._frame.forward(point))
            for _, point in history[start:]
        )
        reason, points, area = Junction(
            self._grid.data, info.width, info.resolution, grid.cell(robot)
        ).resolve(trail)
        return reason, tuple(map(grid.center, points)), area
