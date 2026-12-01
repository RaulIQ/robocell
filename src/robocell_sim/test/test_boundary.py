"""Tests for a known-space approach toward an unknown target."""

from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.boundary import Boundary


def test_boundary_uses_the_known_side_of_an_unknown_goal() -> None:
    """An unknown goal gets the nearest connected frontier cell."""
    assert_that(
        Boundary((0, 0, 0, -1, -1, 0, 99, 99, -1, 0), 5).choose((0, 0), (4, 0)),
        equal_to(((2, 0),)),
        "the unknown goal did not get a reachable boundary cell",
    )


def test_boundary_starts_from_the_robots_unknown_cell() -> None:
    """The robot pose seeds the search despite unknown occupancy."""
    assert_that(
        Boundary((-1, 0, -1), 3).choose((0, 0), (2, 0)),
        equal_to(((1, 0),)),
        "the unknown robot cell cannot prevent a frontier search",
    )


def test_boundary_cannot_choose_a_disconnected_frontier() -> None:
    """A frontier beyond an occupied cell is outside the reachable area."""
    assert_that(
        Boundary((0, 99, 0, -1), 4).choose((0, 0), (3, 0)),
        equal_to(()),
        "the isolated frontier cannot be offered",
    )


def test_boundary_keeps_a_known_approach() -> None:
    """A newly visible free goal supersedes the boundary."""
    assert_that(
        Boundary((0, 0, 0, 19), 4).choose((0, 0), (3, 0)),
        equal_to(((3, 0),)),
        "the ordinary approach was not restored",
    )
