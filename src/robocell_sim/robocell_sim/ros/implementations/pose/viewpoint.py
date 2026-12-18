"""Convert recent map observations to a reachable, camera-facing view."""

from collections.abc import Callable, Sequence
from dataclasses import dataclass
from functools import partial
from math import atan2, hypot
from typing import final, override

from nav_msgs.msg import OccupancyGrid
from rclpy.time import Time

from robocell_sim.robot.implementations.following.viewpoint import viewpoint
from robocell_sim.robot.interfaces.searching import Point
from robocell_sim.robot.interfaces.seeking import Projection, View
from robocell_sim.robot.interfaces.viewing import Viewing
from robocell_sim.ros.implementations.pose.grid import Grid
from robocell_sim.ros.implementations.pose.planar import Planar
from robocell_sim.ros.implementations.pose.unreachable import UnreachableError
from robocell_sim.ros.messages import Buffer

_MIN_TRAVEL = 0.1


@final
@dataclass(frozen=True)
class Viewpoint(Viewing):
    """Project the continuation of the observed track into a free cell."""

    _maps: Sequence[OccupancyGrid]
    _buffer: Buffer
    _log: Callable[[str], None]

    @override
    def __call__(self, previous: Point, last: Point) -> Projection:
        """Supply robot-frame sightings and a map-frame choice."""
        robot = self._buffer.lookup_transform("map", "base_footprint", Time())
        frame = Planar(
            self._buffer.lookup_transform("map", "odom", Time()).transform
        )
        position = robot.transform.translation
        base = Planar(robot.transform)
        start = frame.forward(previous)
        end = frame.forward(last)
        return (
            base.inverse(start),
            base.inverse(end),
            partial(self.choose, (position.x, position.y), (start, end)),
        )

    @override
    def choose(
        self,
        robot: Point,
        track: tuple[Point, Point],
        rejected: tuple[Point, ...],
    ) -> View:
        grid = self._maps[-1]
        area = Grid(grid)
        previous, last = track
        choices = viewpoint(
            grid.data,
            grid.info.width,
            grid.info.resolution,
            area.cell(robot),
            area.cell(previous),
            area.cell(last),
            tuple(area.cell(point) for point in rejected),
        )
        if not choices:
            error = (
                f"No reachable search viewpoint from {robot} "
                f"toward {previous} and {last} "
                f"with robot cell {area.occupancy(area.cell(robot))} "
                f"and target cell {area.occupancy(area.cell(last))}"
            )
            raise UnreachableError(error)
        point = area.center(choices[0])
        self._log(f"Searching from viewpoint ({point[0]:.2f}, {point[1]:.2f})")
        return point, self.heading(robot, track, point), grid.header.frame_id

    @override
    def heading(
        self, robot: Point, track: tuple[Point, Point], point: Point
    ) -> float:
        """Face the direction of travel from the chosen position."""
        previous, last = track
        dx, dy = last[0] - previous[0], last[1] - previous[1]
        if hypot(dx, dy) < _MIN_TRAVEL:
            dx, dy = last[0] - robot[0], last[1] - robot[1]
        scale = 0.7 / max(hypot(dx, dy), 0.001)
        return atan2(
            last[1] + scale * dy - point[1],
            last[0] + scale * dx - point[0],
        )
