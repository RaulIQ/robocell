"""Tests for preserving measured obstacles in the home map."""

from math import sqrt

import numpy as np
import pytest
from geometry_msgs.msg import Quaternion
from hamcrest import assert_that, equal_to
from robocell_sim.charted import Charted
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.implementations.pose.coverage import Coverage
from robocell_sim.ros.messages import Buffer, OccupancyGrid, Transform

from test.kept import Kept


def test_coverage_extends_the_map_without_clearing_slam_obstacles() -> None:
    """Only unknown cells traversed by the robot become free."""
    assert_that(
        Coverage(np.array([[-1, 100], [-1, -1]], dtype=np.int8))(
            np.array([[-1, 0], [0, 0], [1, 0]], dtype=np.int64),
        )[0].tolist(),
        equal_to([[0, 0, 100], [-1, -1, -1]]),
        "the traversed cells did not extend the map or obscured an obstacle",
    )


@pytest.mark.parametrize(
    "components",
    [(0.0, 0.0, sqrt(0.5), sqrt(0.5)), (0.5, 0.5, 0.5, 0.5)],
    ids=["planar", "tilted"],
)
def test_charted_projects_a_quarter_turn_even_with_roll(
    components: tuple[float, float, float, float],
) -> None:
    """Both poses turn east into north despite different roll angles."""
    x, y, z, w = components
    grid = OccupancyGrid()
    grid.info.resolution = 0.025
    cells = Charted(Buffer(), Kept(pytest.fail), Latest(), {(40, 0)}).trail(
        grid, Transform(rotation=Quaternion(x=x, y=y, z=z, w=w))
    )
    assert_that(
        tuple((cells.min(axis=0) + cells.max(axis=0)) // 2),
        equal_to((-1, 40)),
        "map coverage did not retain the heading of the tilted transform",
    )


def test_a_delayed_grid_cannot_replace_the_latest_home_revision() -> None:
    """A later receipt can still describe an earlier SLAM state."""
    maps: Latest[OccupancyGrid] = Latest()
    home = Charted(Buffer(), Kept(pytest.fail), maps, {(1, 0)})
    for stamp in (7, 9, 8):
        message = OccupancyGrid()
        message.header.stamp.sec = stamp
        home.map(message)
    assert_that(
        maps.read()[0].header.stamp.sec,
        equal_to(9),
        "Home did not retain the most recent source timestamp",
    )
