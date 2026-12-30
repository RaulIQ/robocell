"""The observation history follows a single current map correction."""

from math import inf, nan, sqrt

import pytest
from hamcrest import (
    assert_that,
    close_to,
    contains_exactly,
    equal_to,
    greater_than,
)
from robocell_algorithms.following.route import Route
from robocell_core.space import Cell
from robocell_sim.ros.implementations.pose.grid import Grid
from robocell_sim.ros.implementations.pose.mapped import Mapped
from robocell_sim.ros.implementations.pose.planar import Planar
from robocell_sim.ros.messages import OccupancyGrid, Transform


def corridor() -> OccupancyGrid:
    """Build a straight corridor closed at both ends."""
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.width = 60
    grid.info.height = 15
    grid.info.resolution = 0.05
    grid.data = [100] * 60 + ([100] + [0] * 58 + [100]) * 13 + [100] * 60
    return grid


def test_a_frame_correction_moves_every_observation_together() -> None:
    """A rotated odometry track enters the corridor in map coordinates."""
    correction = Transform()
    correction.translation.x = 1.425
    correction.translation.y = 0.375
    correction.rotation.z = sqrt(0.5)
    correction.rotation.w = sqrt(0.5)
    history = (
        (1, (0.0, 0.25)),
        (300000001, (0.0, 0.125)),
        (600000001, (0.0, 0.0)),
    )
    reason, points, area = Mapped(corridor(), Planar(correction)).resolve(
        history, (0.5, 0.35)
    )
    assert_that(
        (reason, *points[0], (28, 7) in area),
        contains_exactly(
            equal_to("passage"),
            greater_than(2.5),
            close_to(0.375, 0.06),
            equal_to(obj=True),
        ),
        "The correction did not rotate all sightings into the same corridor",
    )


def test_a_capture_gap_cannot_establish_an_entrance() -> None:
    """The last position has no recent predecessor after a loss."""
    history = ((7, (0.31, 0.42)), (500000008, (0.92, 0.44)))
    assert_that(
        Mapped(corridor(), Planar(Transform())).resolve(history, (0.5, 0.35)),
        equal_to(("unknown", (), frozenset())),
        "The gap did not invalidate prior branch evidence",
    )


def test_an_invalid_map_resolution_cannot_create_a_route() -> None:
    """Reject an incomplete map before converting world distances."""
    grid = corridor()
    grid.info.resolution = 0.0
    assert_that(
        Mapped(grid, Planar(Transform())).resolve(
            ((7, (0.31, 0.42)), (177000007, (0.92, 0.44))), (0.5, 0.35)
        ),
        equal_to(("unknown", (), frozenset())),
        "Incomplete map metadata did not stop the search",
    )


@pytest.mark.parametrize("value", [inf, nan])
def test_a_nonfinite_observation_cannot_create_a_goal(value: float) -> None:
    """A broken capture cannot reach the grid conversion."""
    history = ((7, (value, 0.42)), (177000007, (0.92, 0.44)))
    assert_that(
        Mapped(corridor(), Planar(Transform())).resolve(history, (0.5, 0.35)),
        equal_to(("unknown", (), frozenset())),
        "The malformed sighting did not stop the search",
    )


@pytest.mark.parametrize(
    ("width", "height", "rotation"),
    [(0, 15, 0.0), (60, 0, 0.0), (59, 15, 0.0), (60, 15, 0.5)],
)
def test_invalid_map_geometry_cannot_offer_a_view(
    width: int, height: int, rotation: float
) -> None:
    """Reject malformed or rotated maps before converting a point."""
    grid = corridor()
    grid.info.width = width
    grid.info.height = height
    grid.info.origin.orientation.z = rotation
    history = ((7, (0.31, 0.42)), (177000007, (0.92, 0.44)))
    assert_that(
        Mapped(grid, Planar(Transform())).resolve(history, (0.5, 0.35)),
        equal_to(("unknown", (), frozenset())),
        "The unsupported map did not stop the search",
    )


def pillar(end: int) -> OccupancyGrid:
    """Add an isolated obstruction next to an observed entry."""
    grid = corridor()
    grid.info.width = grid.info.height = 79
    cells = [100] * (79 * 79)
    for y in range(1, 74):
        cells[79 * y + 49 : 79 * y + 68] = [
            end if y in range(1, 11) else 0
        ] * 19
    for y in range(40, 54):
        cells[79 * y + 10 : 79 * y + 49] = [0] * 39
    for y in range(37, 40):
        cells[79 * y + 60] = 100
    grid.data = cells
    return grid


@pytest.mark.parametrize("end", [-1, 0])
def test_an_obstructed_start_keeps_the_robot_before_the_entered_arm(
    end: int,
) -> None:
    """An observed entry beside a pillar lacks the clearance to plan."""
    entrance = 2.1
    grid = pillar(end)
    history = tuple(
        (
            100000000 * i,
            (3.025 if y in range(39, 43) else 3.075, 0.05 * y + 0.025),
        )
        for i, y in enumerate(range(42, 36, -1))
    )
    reason, points, area = Mapped(grid, Planar(Transform())).resolve(
        history, (2.125, 2.375)
    )
    assert_that(
        (
            reason,
            bool(points),
            all(y - 0.19 >= entrance for _, y in points),
            (60, 37) in area,
        ),
        equal_to(("observation", True, True, False)),
        "An unsafe start did not limit travel to a clear approach",
    )


def test_a_gap_in_the_sightline_cannot_rescue_an_unsafe_start() -> None:
    """A missing row prevents a known ray to the captured point."""
    grid = pillar(0)
    for x in range(49, 68):
        grid.data[79 * 41 + x] = -1
    history = tuple(
        (100000000 * i, (3.075, 0.05 * y + 0.025))
        for i, y in enumerate(range(42, 36, -1))
    )
    reason, points, _ = Mapped(grid, Planar(Transform())).resolve(
        history, (2.125, 2.375)
    )
    assert_that(
        (reason, points),
        equal_to(("unknown", ())),
        "The unseen row did not prevent an unsupported observation",
    )


@pytest.mark.parametrize("robot", [(54, 35), (53, 34), (54, 38)])
def test_a_robot_past_the_approach_cannot_reverse_to_observe(
    robot: tuple[int, int],
) -> None:
    """Lateral displacement can make a point behind the entrance seem closer."""
    trail = ((60, 42), (60, 41), (60, 40), (60, 39), (61, 38), (61, 37))
    reason, points, _ = Mapped(pillar(-1), Planar(Transform())).route(
        trail, robot
    )
    assert_that(
        (reason, points),
        equal_to(("unknown", ())),
        "The approach did not stay behind a robot inside the arm",
    )


@pytest.mark.parametrize("robot", [(60, 47), (61, 47)])
def test_an_arrival_keeps_the_current_view_for_the_final_turn(
    robot: tuple[int, int],
) -> None:
    """The camera still needs to face the sighting once the drive finishes."""
    trail = ((60, 42), (60, 41), (60, 40), (60, 39), (61, 38), (61, 37))
    reason, points, _ = Mapped(pillar(-1), Planar(Transform())).route(
        trail, robot
    )
    assert_that(
        (reason, points),
        equal_to(("observation", (robot,))),
        "The current approach did not remain available for the turn",
    )


@pytest.mark.parametrize("robot", [(54, 35), (42, 47)])
def test_a_rotated_track_preserves_the_headless_route(robot: Cell) -> None:
    """Compare the candidate cells and allowed region after an odometry correction."""
    message = pillar(-1)
    message.info.origin.position.x = -1.125
    message.info.origin.position.y = -2.075
    grid = Grid(message)
    correction = Transform()
    correction.rotation.z = correction.rotation.w = sqrt(0.5)
    trail = ((60, 42), (60, 41), (60, 40), (60, 39), (61, 38), (61, 37))
    history = tuple(
        (index * 100_000_000, (y, -x))
        for index, (x, y) in enumerate(map(grid.center, trail))
    )
    reason, points, area = Mapped(message, Planar(correction)).resolve(
        history, grid.center(robot)
    )
    assert_that(
        (reason, tuple(map(grid.cell, points)), area),
        equal_to(
            Route(message.data, 79, 0.05, grid.cell).resolve(trail, robot)
        ),
        "A rotated odometry track did not preserve the mapped route",
    )
