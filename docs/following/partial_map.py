"""Observe static fixture cells from the simulated depth camera."""

import math
from array import array
from collections.abc import Callable

import numpy as np
from nav_msgs.msg import OccupancyGrid
from robocell_sim.ros.implementations.camera.filmed import _MIN_DEPTH

from docs.following.metrics import Pose
from docs.following.occlusion import fixture
from docs.following.scenarios import Scenario, robot_origin


def unknown(source: OccupancyGrid) -> OccupancyGrid:
    """Allocate a separate publication buffer with the same registration."""
    grid = OccupancyGrid(info=source.info)
    grid.header.frame_id = source.header.frame_id
    grid.data = array("b", [-1]) * len(source.data)
    return grid


def camera(scenario: Scenario) -> Callable[[Pose], tuple[Pose, float]]:
    """Project the horizontal MJCF depth mount into the fixed map frame."""
    model = fixture(scenario)
    index = model.camera("camera_depth").id
    forward, left, _ = model.cam_pos[index]
    width, height = model.cam_resolution[index]
    angle = math.atan(math.tan(math.radians(model.cam_fovy[index]) / 2) * width / height)
    x, y, _ = robot_origin(scenario)

    def view(robot: Pose) -> tuple[Pose, float]:
        cosine, sine = math.cos(robot.yaw), math.sin(robot.yaw)
        return Pose(
            robot.x - x + forward * cosine - left * sine,
            robot.y - y + forward * sine + left * cosine,
            robot.yaw,
        ), angle

    return view


def visible(source: OccupancyGrid, x: float, y: float, u: int, v: int) -> bool:
    """Walk grid crossings up to the destination, including the near blind zone."""
    column, row = math.floor(x), math.floor(y)
    dx, dy = u + 0.5 - x, v + 0.5 - y
    east, north = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
    horizontal = abs(column + (dx > 0) - x) * abs(dy)
    vertical = abs(row + (dy > 0) - y) * abs(dx)
    width = source.info.width
    while (column, row) != (u, v):
        index = row * width + column
        if source.data[index]:
            return False
        if math.isclose(horizontal, vertical, abs_tol=1e-12):
            if source.data[index + east] or source.data[index + north * width]:
                return False
            column += east
            row += north
            horizontal += abs(dy)
            vertical += abs(dx)
        elif horizontal < vertical:
            column += east
            horizontal += abs(dy)
        else:
            row += north
            vertical += abs(dx)
    return True


def initialize(source: OccupancyGrid, grid: OccupancyGrid) -> None:
    """Simulate one unobstructed azimuth sweep from the base at spawn."""
    reveal(source, grid, Pose(0.0, 0.0, 0.0), math.pi, 0.65, minimum=0.0)


def reveal(
    source: OccupancyGrid, grid: OccupancyGrid, pose: Pose, angle: float, limit: float,
    *, minimum: float = _MIN_DEPTH,
) -> None:
    """Accumulate visible cell centres without sampling through obstacles."""
    info = source.info
    origin = info.origin.position
    x = float((pose.x - origin.x) / info.resolution)
    y = float((pose.y - origin.y) / info.resolution)
    if not (0 <= x < info.width and 0 <= y < info.height):
        return
    rows, columns = np.ogrid[:info.height, :info.width]
    dx, dy = columns + 0.5 - x, rows + 0.5 - y
    cosine, sine = math.cos(pose.yaw), math.sin(pose.yaw)
    distance = np.hypot(dx, dy) * info.resolution
    candidates = (
        (np.frombuffer(grid.data, dtype=np.int8).reshape(distance.shape) == -1)
        & (distance >= minimum)
        & (distance <= limit)
        & ((dx * cosine + dy * sine) * info.resolution >= distance * math.cos(angle))
    )
    for row, column in np.argwhere(candidates).tolist():
        if visible(source, x, y, column, row):
            index = row * info.width + column
            grid.data[index] = source.data[index]
