"""Tests for choosing an approach point before planning to an obstacle."""

from math import dist

from hamcrest import assert_that, close_to, equal_to
from robocell_sim.robot.implementations.following.approached import Approached, route


def test_approach_stays_a_meter_before_the_target() -> None:
    """The endpoint is separated from the object's occupied cell."""
    assert_that(
        Approached(1.0)((0.0, -1.6), (0.0, 0.0)),
        equal_to((0.0, -0.6000000000000001)),
        "the approach point did not stop before the target",
    )


def test_approach_doesnt_reverse_when_the_target_is_close() -> None:
    """A target already inside the following distance leaves the robot still."""
    assert_that(
        Approached(0.8)((0.17, -0.23), (0.31, -0.09)),
        equal_to((0.31, -0.09)),
        "a nearby target did not leave the robot at its current position",
    )


def test_approach_leaves_room_for_an_oncoming_target() -> None:
    history = ((1_300_000_000, (0.27, 1.94)), (2_700_000_000, (0.27, 1.76)))
    assert_that(
        Approached(1.0, history)((0.27, 1.76), (0.27, 0.62)),
        equal_to((0.27, 0.62)),
        "the robot advanced into the space covered by the approaching target",
    )


def test_approach_keeps_the_requested_distance_from_a_receding_target() -> None:
    history = ((1_400_000_000, (1.13, 0.38)), (2_600_000_000, (1.41, 0.38)))
    assert_that(
        Approached(0.82, history)((1.41, 0.38), (-0.19, 0.38))[0],
        close_to(0.59, 1e-10),
        "the receding target changed the requested distance",
    )


def test_approach_drops_the_margin_when_the_target_stops() -> None:
    history = ((1_700_000_000, (2.31, -0.47)), (3_100_000_000, (2.31, -0.47)))
    assert_that(
        Approached(0.91, history)((2.31, -0.47), (0.32, -0.47))[0],
        close_to(1.40, 1e-10),
        "the stationary target retained an extra margin",
    )


def test_approach_handles_a_target_at_the_robot_position() -> None:
    """Coincident coordinates require no division or motion."""
    assert_that(
        Approached(0.9)((0.37, -0.19), (0.37, -0.19)),
        equal_to((0.37, -0.19)),
        "a coincident target did not leave the robot still",
    )


def test_approach_preserves_the_requested_distance_on_a_diagonal() -> None:
    """The offset follows the target bearing rather than either map axis."""
    assert_that(
        dist(Approached(1.3)((2.7, -3.9), (-0.3, 0.1)), (2.7, -3.9)),
        close_to(1.3, 1e-10),
        "the diagonal approach did not preserve the following distance",
    )


def test_follow_approaches_the_observed_bend_before_cutting_across_it() -> None:
    trail = ((0.0, 0.0), (0.6, 0.0), (1.2, 0.0), (1.2, 0.6), (1.2, 1.2))
    assert_that(
        route(trail, 0.8, (1.2, 1.4), (0.3, 0.0)),
        equal_to(((1.2, 0.0),)),
        "the stand-off goal cut across the observed bend",
    )


def test_follow_doesnt_drive_past_an_approaching_cube_to_retrace_its_path() -> None:
    assert_that(
        route(((3.5, 0.0), (3.0, 0.0), (2.5, 0.0)), 1.0, (2.0, 0.0), (0.0, 0.0)),
        equal_to(()),
        "a trail on the far side of the cube displaced the stand-off goal",
    )
