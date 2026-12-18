"""Tests for predicted camera targets on the map."""

from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.corridor import Corridor


def test_a_sideways_offset_turns_with_the_observed_track() -> None:
    """The target moved north by five cells over half a meter."""
    assert_that(
        Corridor((13, 17), (0, 5), 0.5)(0.7, 0.2),
        equal_to((11, 24)),
        "The lateral offset did not rotate with the track",
    )
