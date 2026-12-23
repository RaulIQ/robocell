"""Verify the geometry of the complete-map prediction experiment."""

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.junction import Junction
from robocell_sim.ros.implementations.pose.grid import Grid

from docs.following.full_map import occupancy
from docs.following.scenarios import robot_origin, single_bend, trials


@pytest.mark.parametrize("name", ["bends_1", "partitioned"])
def test_complete_map_contains_the_route_before_motion(name: str) -> None:
    scenario = next(s for s in trials() if s.name == name)
    message = occupancy(scenario)
    grid = Grid(message)
    x, y, _ = robot_origin(scenario)
    assert_that(
        (
            set(message.data),
            grid.occupancy(grid.cell((0.0, 0.0))),
            tuple(
                grid.occupancy(grid.cell((u - x, v - y)))
                for u, v, _ in scenario.route
            ),
            grid.occupancy(grid.cell((1.2 - x, -2.5 - y))),
        ),
        equal_to(({0, 100}, "0", ("0",) * len(scenario.route), "100")),
        "The fixed map did not preserve the known route and physical wall",
    )


def test_a_complete_single_bend_map_has_one_forward_passage() -> None:
    message = occupancy(single_bend())
    grid = Grid(message)
    reason, points, _ = Junction(
        message.data,
        message.info.width,
        message.info.resolution,
        grid.cell((0.0, 0.0)),
    ).resolve(tuple(map(grid.cell, ((1.1, 0.3), (1.55, 0.3)))))
    assert_that(
        (reason, len(points), all(grid.center(p)[1] > 0.8 for p in points)),
        equal_to(("passage", 1, True)),
        "The complete turn did not retain a single forward continuation",
    )
