"""Convert recent map observations to a reachable, camera-facing search pose."""

from collections.abc import Sequence
from math import atan2, cos, hypot, sin

from nav_msgs.msg import OccupancyGrid

from robocell_sim.robot.implementations.following.viewpoint import viewpoint
from robocell_sim.ros.implementations.pose.frontier import cell, occupancy
from robocell_sim.ros.implementations.pose.unreachable import UnreachableError
from robocell_sim.ros.messages import PoseStamped


def search_pose(
    grid: OccupancyGrid, robot: tuple[float, float],
    previous: tuple[float, float], last: tuple[float, float], failed: Sequence[tuple[float, float]],
) -> PoseStamped:
    """Face the continuation of the observed track from a connected free cell."""
    choices = viewpoint(
        grid.data, grid.info.width, grid.info.resolution,
        cell(robot, grid), cell(previous, grid), cell(last, grid), tuple(cell(point, grid) for point in failed),
    )
    if not choices:
        raise UnreachableError(
            f"No reachable search viewpoint from {robot} toward {previous} and {last} "
            f"with robot cell {occupancy(grid, cell(robot, grid))} and target cell {occupancy(grid, cell(last, grid))}"
        )
    dx, dy = last[0] - previous[0], last[1] - previous[1]
    if hypot(dx, dy) < 0.1:
        dx, dy = last[0] - robot[0], last[1] - robot[1]
    scale = 0.7 / max(hypot(dx, dy), 0.001)
    pose = PoseStamped()
    pose.header.frame_id = grid.header.frame_id
    point = pose.pose.position
    point.x = grid.info.origin.position.x + (choices[0][0] + 0.5) * grid.info.resolution
    point.y = grid.info.origin.position.y + (choices[0][1] + 0.5) * grid.info.resolution
    angle = atan2(last[1] + scale * dy - point.y, last[0] + scale * dx - point.x)
    pose.pose.orientation.z = sin(angle / 2)
    pose.pose.orientation.w = cos(angle / 2)
    return pose
