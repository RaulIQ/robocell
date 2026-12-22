"""Convert recent map observations to a reachable, camera-facing view."""

from collections.abc import Callable, Sequence
from dataclasses import dataclass
from functools import partial
from typing import final, override

from rclpy.time import Time

from robocell_sim.robot.implementations.following.sightline import Sightline
from robocell_sim.robot.implementations.following.viewpoint import Vantage
from robocell_sim.robot.interfaces.searching import Point
from robocell_sim.robot.interfaces.seeking import Projection, View
from robocell_sim.robot.interfaces.viewing import Viewing
from robocell_sim.ros.implementations.pose.grid import Grid
from robocell_sim.ros.implementations.pose.planar import Planar
from robocell_sim.ros.implementations.pose.unreachable import UnreachableError
from robocell_sim.ros.messages import Buffer, OccupancyGrid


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
        positions = Vantage(
            grid.data,
            grid.info.width,
            grid.info.resolution,
            tuple(area.cell(point) for point in rejected),
        )
        choices = Sightline(positions, area.cell, area.center)(robot, track)
        if not choices:
            error = (
                f"No reachable search viewpoint from {robot} "
                f"toward {previous} and {last} "
                f"with robot cell {area.occupancy(area.cell(robot))} "
                f"and target cell {area.occupancy(area.cell(last))}"
            )
            raise UnreachableError(error)
        point, heading = choices[0]
        self._log(f"Searching from viewpoint ({point[0]:.2f}, {point[1]:.2f})")
        return point, heading, grid.header.frame_id
