"""Tests for navigation along a measured track."""

from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.traced import Traced


def test_a_receding_target_leads_to_the_observed_bend() -> None:
    """The waypoint preserves the turn in the track."""
    trail = ((0.0, 0.0), (0.6, 0.0), (1.2, 0.0), (1.2, 0.6), (1.2, 1.2))
    assert_that(
        Traced(trail, 0.8)((1.2, 1.4), (0.3, 0.0)),
        equal_to(((1.2, 0.0),)),
        "The route did not preserve the observed bend",
    )


def test_an_oncoming_cube_cannot_lead_the_robot_past_it() -> None:
    """The far side of the cube offers no waypoint."""
    trail = ((3.5, 0.0), (3.0, 0.0), (2.5, 0.0))
    assert_that(
        Traced(trail, 1.0)((2.0, 0.0), (0.0, 0.0)),
        equal_to(()),
        "The route did not reject a waypoint beyond the cube",
    )


def test_a_straight_track_preserves_the_requested_distance() -> None:
    """The waypoint lies between two sightings even with a repeated point."""
    trail = ((0.17, 0.38), (1.54, 0.38), (1.54, 0.38))
    assert_that(
        Traced(trail, 0.75)((2.0, 0.38), (-0.19, 0.38)),
        equal_to(((1.25, 0.38),)),
        "The route did not interpolate the requested distance",
    )


def test_a_nearby_target_cannot_trigger_a_detour() -> None:
    """The robot stops inside the requested distance."""
    trail = ((0.17, 0.38), (1.54, 0.38))
    assert_that(
        Traced(trail, 0.75)((2.0, 0.38), (1.32, 0.38)),
        equal_to(()),
        "The route did not stop inside the requested distance",
    )
