"""Navigation goals constrained by reachable map frontiers."""

from collections.abc import Callable, Sequence
from dataclasses import dataclass
from typing import final

from rclpy.time import Time

from robocell_sim.robot.interfaces.searching import Point
from robocell_sim.ros.implementations.pose.grid import Grid
from robocell_sim.ros.implementations.pose.planar import Planar
from robocell_sim.ros.implementations.pose.unreachable import UnreachableError
from robocell_sim.ros.interfaces.transforms import Transforms
from robocell_sim.ros.messages import OccupancyGrid

_NO_MAP = "No occupancy map is available for frontier selection"


@final
@dataclass(frozen=True)
class Frontiers:
    """Choose a reachable frontier for an unmapped approach."""

    _maps: Sequence[OccupancyGrid]
    _buffer: Transforms
    _approach: Callable[[Point, Point], Point]
    _report: Callable[[bool], None]

    def __call__(self, target: Point, robot: Point) -> Point:
        """Select the arrival point in odometry before computing yaw."""
        if not self._maps:
            raise UnreachableError(_NO_MAP)
        approach = self._approach(target, robot)
        message = self._maps[-1]
        grid = Grid(message)
        frame = Planar(
            self._buffer.lookup_transform(
                message.header.frame_id, "odom", Time()
            ).transform
        )
        destination = grid.cell(frame.forward(approach))
        choice = grid.choose(grid.cell(frame.forward(robot)), destination)
        self._report(choice != destination)
        return (
            frame.inverse(grid.center(choice))
            if choice != destination
            else approach
        )
