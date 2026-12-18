"""Tests for preserving measured obstacles in the home map."""

import numpy as np
from hamcrest import assert_that, equal_to
from robocell_sim.ros.implementations.pose.coverage import Coverage


def test_coverage_extends_the_map_without_clearing_slam_obstacles() -> None:
    """Only unknown cells traversed by the robot become free."""
    assert_that(
        Coverage(np.array([[-1, 100], [-1, -1]], dtype=np.int8))(
            np.array([[-1, 0], [0, 0], [1, 0]], dtype=np.int64),
        )[0].tolist(),
        equal_to([[0, 0, 100], [-1, -1, -1]]),
        "the traversed cells did not extend the map or obscured an obstacle",
    )
