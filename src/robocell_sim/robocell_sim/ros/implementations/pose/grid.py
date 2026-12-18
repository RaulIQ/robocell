"""Reachable cells on the latest occupancy grid."""

from dataclasses import dataclass
from math import floor
from typing import final, override

from robocell_sim.robot.implementations.following.boundary import Boundary
from robocell_sim.robot.interfaces.searching import Point
from robocell_sim.robot.interfaces.space import Cell
from robocell_sim.ros.implementations.pose.unreachable import UnreachableError
from robocell_sim.ros.interfaces.terrain import Terrain
from robocell_sim.ros.messages import OccupancyGrid


@final
@dataclass(frozen=True)
class Grid(Terrain):
    """Resolve positions and frontiers on one map snapshot."""

    _grid: OccupancyGrid

    @override
    def cell(self, point: Point) -> Cell:
        origin = self._grid.info.origin.position
        spacing = self._grid.info.resolution
        return (
            floor((point[0] - origin.x) / spacing),
            floor((point[1] - origin.y) / spacing),
        )

    @override
    def center(self, cell: Cell) -> Point:
        origin = self._grid.info.origin.position
        spacing = self._grid.info.resolution
        return (
            origin.x + (cell[0] + 0.5) * spacing,
            origin.y + (cell[1] + 0.5) * spacing,
        )

    @override
    def occupancy(self, cell: Cell) -> str:
        x, y = cell
        info = self._grid.info
        if x < 0 or y < 0 or x >= info.width or y >= info.height:
            return "outside"
        return str(self._grid.data[y * info.width + x])

    @override
    def choose(self, robot: Cell, target: Cell) -> Cell:
        choices = Boundary(self._grid.data, self._grid.info.width).choose(
            robot, target
        )
        if not choices:
            error = (
                f"No connected frontier from {robot}({self.occupancy(robot)}) "
                f"to {target}({self.occupancy(target)})"
            )
            raise UnreachableError(error)
        return choices[0]
