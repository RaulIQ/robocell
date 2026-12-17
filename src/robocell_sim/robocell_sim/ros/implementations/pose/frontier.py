"""Navigation goals constrained by reachable map frontiers."""

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from math import atan2, cos, floor, sin
from typing import Protocol, final

from nav_msgs.msg import OccupancyGrid  # type: ignore[import-untyped]
from rclpy.time import Time

from robocell_sim.robot.implementations.following.approached import Point
from robocell_sim.robot.implementations.following.boundary import Boundary, Cell
from robocell_sim.ros.implementations.pose.unreachable import UnreachableError
from robocell_sim.ros.messages import Transform, TransformStamped


class _Transforms(Protocol):
    """Provide the frame lookup needed by map-guided goals."""

    def lookup_transform(
        self, target_frame: str, source_frame: str, time: Time
    ) -> TransformStamped:
        """Return a coordinate transform at the requested time."""
        ...


def forward(point: tuple[float, float], transform: Transform) -> tuple[float, float]:
    """Apply a planar transform to a point."""
    yaw = atan2(
        2 * (transform.rotation.w * transform.rotation.z),
        1 - 2 * transform.rotation.z**2,
    )
    return (
        transform.translation.x + cos(yaw) * point[0] - sin(yaw) * point[1],
        transform.translation.y + sin(yaw) * point[0] + cos(yaw) * point[1],
    )


def inverse(point: tuple[float, float], transform: Transform) -> tuple[float, float]:
    """Apply the inverse planar transform to a point."""
    yaw = atan2(
        2 * (transform.rotation.w * transform.rotation.z),
        1 - 2 * transform.rotation.z**2,
    )
    offset = (
        point[0] - transform.translation.x,
        point[1] - transform.translation.y,
    )
    return (
        cos(yaw) * offset[0] + sin(yaw) * offset[1],
        -sin(yaw) * offset[0] + cos(yaw) * offset[1],
    )


def cell(point: tuple[float, float], grid: OccupancyGrid) -> Cell:
    """Convert a metric map position into occupancy-grid coordinates."""
    origin = grid.info.origin.position
    spacing = grid.info.resolution
    return (
        floor((point[0] - origin.x) / spacing),
        floor((point[1] - origin.y) / spacing),
    )


def occupancy(grid: OccupancyGrid, position: Cell) -> str:
    """Describe a cell coordinate and its occupancy for diagnostics."""
    x, y = position
    if x < 0 or y < 0 or x >= grid.info.width or y >= grid.info.height:
        return "outside"
    return str(grid.data[y * grid.info.width + x])


def selection(
    grid: OccupancyGrid,
    transform: Transform,
    approach: tuple[float, float],
    robot: tuple[float, float],
) -> tuple[Cell, Cell]:
    """Select a frontier and retain the target cell for mode detection."""
    target_cell = cell(forward(approach, transform), grid)
    robot_cell = cell(forward(robot, transform), grid)
    choices = Boundary(grid.data, grid.info.width).choose(robot_cell, target_cell)
    if not choices:
        error = (
            "No connected frontier: "
            f"robot={robot_cell}({occupancy(grid, robot_cell)}), "
            f"target={target_cell}({occupancy(grid, target_cell)})"
        )
        raise UnreachableError(error)
    return choices[0], target_cell


def waypoint(
    choice: Cell, grid: OccupancyGrid, transform: Transform
) -> tuple[float, float]:
    """Convert a selected cell center back into the odometry frame."""
    origin = grid.info.origin.position
    spacing = grid.info.resolution
    selected = (
        origin.x + (choice[0] + 0.5) * spacing,
        origin.y + (choice[1] + 0.5) * spacing,
    )
    return inverse(selected, transform)


@final
@dataclass(frozen=True)
class Frontiers:
    """Choose a reachable frontier for an unmapped approach."""

    _maps: deque[OccupancyGrid]
    _buffer: _Transforms
    _approach: Callable[[Point, Point], Point]
    _report: Callable[[bool], None] = lambda _: None

    def __call__(self, target: Point, robot: Point) -> Point:
        """Select the arrival point in odometry before computing yaw."""
        if not self._maps:
            error = "No occupancy map is available for frontier selection"
            raise UnreachableError(error)
        approach = self._approach(target, robot)
        grid = self._maps[-1]
        transform = self._buffer.lookup_transform(
            grid.header.frame_id, "odom", Time()
        ).transform
        choice, destination = selection(grid, transform, approach, robot)
        frontier = choice != destination
        self._report(frontier)
        return waypoint(choice, grid, transform) if frontier else approach
