"""Check camera visibility and isolation of the partial fixture."""

import math

import pytest
from hamcrest import assert_that, equal_to
from nav_msgs.msg import OccupancyGrid
from robocell_sim.robot.implementations.following.clearance import Clearance
from robocell_sim.robot.implementations.following.floor import Floor
from robocell_sim.robot.implementations.following.passages import Passages
from robocell_sim.ros.implementations.pose.grid import Grid

from docs.following.full_map import occupancy
from docs.following.metrics import Pose
from docs.following.partial_map import camera, initialize, reveal, unknown
from docs.following.scenarios import double_bend_outage, single_bend_outage


def room(wall: int) -> OccupancyGrid:
    grid = OccupancyGrid()
    grid.info.width = 45
    grid.info.height = 31
    grid.info.resolution = 0.1
    grid.info.origin.position.x = -1.05
    grid.info.origin.position.y = -1.55
    grid.data = [100 if x == wall else 0 for _ in range(31) for x in range(45)]
    return grid


def test_the_initial_map_has_only_unknown_cells() -> None:
    source = room(22)
    grid = unknown(source)
    assert_that(
        (grid.info, len(grid.data), set(grid.data), set(source.data)),
        equal_to((source.info, 1395, {-1}, {0, 100})),
        "The initial observation leaked geometry or changed the source",
    )


@pytest.mark.parametrize("scan", [False, True])
def test_only_the_initial_scan_connects_the_footprint_to_camera_floor(scan: bool) -> None:
    scenario = double_bend_outage()
    source = occupancy(scenario)
    grid = unknown(source)
    if scan:
        initialize(source, grid)
    reveal(source, grid, *camera(scenario)(Pose(-2.1, -2.5, 0)), 3.0)
    cells = Grid(grid)
    floor = Floor(grid.data, grid.info.width)
    reached = dict(floor.reachable(cells.cell((0.0, 0.0))))
    assert_that(
        (
            all(cells.cell((x, y)) in reached for x in (-0.166, 0.134) for y in (-0.141, 0.141)),
            cells.cell((1.0, 0.0)) in reached,
            cells.occupancy(cells.cell((2.2, 1.13))),
        ),
        equal_to((scan, scan, "-1")),
        "Initialization disconnected the approach or exposed the second bend",
    )


def test_the_initial_scan_stops_at_a_near_wall_in_both_directions() -> None:
    source = room(13)
    source.data[15 * 45 + 8] = 100
    grid = unknown(source)
    initialize(source, grid)
    assert_that(
        [Grid(grid).occupancy((x, 15)) for x in (7, 8, 10, 13, 14)],
        equal_to(["-1", "100", "0", "100", "-1"]),
        "The initial scan cleared a wall or revealed its shadow",
    )


@pytest.mark.parametrize(
    ("wall", "cell", "value"),
    [
        (22, (20, 15), 0),
        (22, (22, 15), 100),
        (22, (23, 15), -1),
        (13, (20, 15), -1),
        (22, (20, 24), -1),
        (22, (14, 15), -1),
        (43, (41, 15), -1),
        (43, (39, 15), 0),
        (43, (10, 15), -1),
    ],
)
def test_a_ray_reveals_only_visible_centres(wall: int, cell: tuple, value: int) -> None:
    source = room(wall)
    grid = unknown(source)
    reveal(source, grid, Pose(0, 0, 0), 0.65, 3.0)
    assert_that(Grid(grid).occupancy(cell), equal_to(str(value)), "The camera misclassified a cell")


def test_a_rotation_preserves_the_previous_view_at_the_map_boundary() -> None:
    source = room(22)
    grid = unknown(source)
    reveal(source, grid, Pose(0, 0, 0), 0.65, 3.0)
    reveal(source, grid, Pose(0, 0, math.pi), 0.65, 3.0)
    assert_that(
        [Grid(grid).occupancy(cell) for cell in ((0, 15), (22, 15), (44, 14))],
        equal_to(["0", "100", "-1"]),
        "The westward view wrapped around the grid or lost the east wall",
    )


def test_a_corner_touch_cannot_leak_through_a_diagonal_wall() -> None:
    source = room(44)
    source.data[15 * 45 + 11] = 100
    grid = unknown(source)
    reveal(source, grid, Pose(*Grid(grid).center((10, 15)), math.pi / 4), 0.65, 3.0)
    assert_that(Grid(grid).occupancy((20, 25)), equal_to("-1"), "A ray slipped past the corner")


def test_passages_and_navfn_cannot_use_unseen_floor() -> None:
    source = room(22)
    grid = unknown(source)
    reveal(source, grid, Pose(0, 0, 0), 0.65, 3.0)
    hidden = (26, 15)
    floor = Floor(grid.data, grid.info.width)
    space = Clearance(floor, Grid(grid).cell, grid.info.resolution, frozenset({hidden}))
    assert_that(
        (
            Grid(source).occupancy(hidden),
            Passages(grid.data, grid.info.width, grid.info.resolution).walk(hidden, ((17, 15),)),
            space.permits(Grid(grid).center(hidden)),
        ),
        equal_to(("0", (frozenset(), {}, 0), False)),
        "Prediction or NavFn gained access to hidden floor",
    )


def test_the_depth_camera_rotates_about_the_robot_origin() -> None:
    pose, angle = camera(single_bend_outage())(Pose(-1.1, -2.5, math.pi / 2))
    assert_that(
        tuple(round(v, 3) for v in (pose.x, pose.y, pose.yaw, angle)),
        equal_to((1.015, 0.076, 1.571, 0.574)),
        "The depth camera did not follow the calibrated mount in map coordinates",
    )


def test_the_l_corridor_hides_the_exit_until_the_camera_moves_to_the_corner() -> None:
    scenario = single_bend_outage()
    source = occupancy(scenario)
    grid = unknown(source)
    initialize(source, grid)
    initial = grid.data[:]
    lens = camera(scenario)
    cell = Grid(grid).cell((2.2, 1.1))
    readings = []
    for pose in (Pose(-2.1, -2.5, 0), Pose(0.1, -2.2, math.pi / 2)):
        reveal(source, grid, *lens(pose), 3.0)
        readings.append(Grid(grid).occupancy(cell))
    assert_that(
        (readings, all(a == -1 or a == b for a, b in zip(grid.data, source.data)),
         all(a == -1 or a == b for a, b in zip(initial, grid.data))),
        equal_to((["-1", "0"], True, True)),
        "The observation exposed the exit early or disagreed with the ideal map",
    )
