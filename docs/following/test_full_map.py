"""Verify the geometry of the complete-map prediction experiment."""

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.ros.implementations.pose.grid import Grid

from docs.following.full_map import occupancy
from docs.following.scenarios import robot_origin, trials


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
