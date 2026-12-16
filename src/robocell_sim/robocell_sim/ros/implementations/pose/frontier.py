"""Navigation goals constrained by reachable map frontiers."""

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from math import atan2, cos, floor, sin
from typing import Protocol, final

from nav_msgs.msg import OccupancyGrid  # type: ignore[import-untyped]
from rclpy.time import Time

from robocell_sim.robot.implementations.following.boundary import Boundary, Cell
from robocell_sim.ros.implementations.pose.goal import Goal
from robocell_sim.ros.implementations.pose.unreachable import UnreachableError
from robocell_sim.ros.messages import PoseStamped, Transform, TransformStamped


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


def guided(
    goal: PoseStamped,
    grid: OccupancyGrid,
    buffer: _Transforms,
    robot: tuple[float, float],
    report: Callable[[bool], None],
) -> PoseStamped:
    """Apply the current map to an ordinary approach goal."""
    transform = buffer.lookup_transform(grid.header.frame_id, "odom", Time()).transform
    position = goal.pose.position
    choice, target_cell = selection(grid, transform, (position.x, position.y), robot)
    if choice != target_cell:
        goal.pose.position.x, goal.pose.position.y = waypoint(choice, grid, transform)
    report(choice != target_cell)
    return goal


@final
@dataclass(frozen=True)
class Frontiers:
    """Choose an intermediate map frontier before restoring the ordinary goal."""

    _maps: deque[OccupancyGrid]
    _buffer: _Transforms
    _goal: Goal
    _report: Callable[[bool], None] = lambda _: None

    def __call__(
        self, observation: PoseStamped, robot: tuple[float, float]
    ) -> PoseStamped:
        """Select a reachable frontier or retain a known target approach."""
        if not self._maps:
            error = "No occupancy map is available for frontier selection"
            raise UnreachableError(error)
        return guided(
            self._goal(observation, robot), self._maps[-1], self._buffer, robot, self._report
        )
