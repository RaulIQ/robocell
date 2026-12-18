"""Metric locations and occupancy on the navigation map."""

from hamcrest import assert_that, equal_to
from robocell_sim.ros.implementations.pose.grid import Grid

from test.test_frontier import grid


def test_a_point_below_the_origin_cannot_wrap_to_the_last_row() -> None:
    """Out-of-map diagnostics distinguish a point below the map."""
    area = Grid(grid((0, 0, 99, -1), 2))
    assert_that(
        area.occupancy(area.cell((0.31, -0.51))),
        equal_to("outside"),
        "The map did not reject a negative row",
    )
