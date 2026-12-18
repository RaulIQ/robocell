"""Holding position after a target disappears."""

from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.settled import Settled


def test_search_holds_position_for_a_nearly_still_target() -> None:
    """A nearby target has barely moved."""
    assert_that(
        Settled(1.0)((0.95, 0.0), (1.013, 0.0)),
        equal_to(obj=True),
        "the robot did not hold position",
    )


def test_search_can_follow_a_target_moving_sideways_at_stand_off() -> None:
    """Lateral motion offers a reliable direction."""
    assert_that(
        Settled(0.87)((0.83, -0.06), (0.83, 0.18)),
        equal_to(obj=False),
        "the robot did not follow a visible turn",
    )


def test_search_can_approach_a_distant_target_without_a_track() -> None:
    """A distant target leaves room for an approach."""
    assert_that(
        Settled(0.73)((1.02, 0.02), (1.02, 0.02)),
        equal_to(obj=False),
        "the search did not respect the following distance",
    )


def test_search_can_recenter_a_still_target_near_the_edge() -> None:
    """Reacquisition can turn toward the edge of the image."""
    assert_that(
        Settled(1.0)((0.86, 0.49), (0.88, 0.51)),
        equal_to(obj=False),
        "the search did not recenter the target",
    )
