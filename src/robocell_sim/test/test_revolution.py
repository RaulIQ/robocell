"""One physical turn on the original camera clock."""

import math

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.revolution import Revolution


def test_a_signed_turn_crosses_yaw_wrap_without_counting_backtracking() -> None:
    """Only cumulative forward progress counts toward a complete turn."""
    arc = Revolution(700, 2.98)
    for index, step in enumerate((2.1, 1.8, 3.9, 5.9, 6.1)):
        arc = arc.advance(701 + index, math.remainder(2.98 + step, math.tau))
    delayed = arc.advance(699, 1.23)
    completed = delayed.advance(706, 2.98)
    assert_that(
        (delayed.complete(), completed.complete()),
        equal_to((False, True)),
        "The signed angle did not require a complete physical revolution",
    )


@pytest.mark.parametrize(
    ("remaining", "possible"), [(7_200_000_000, False), (7_400_000_000, True)]
)
def test_rotation_reserves_time_for_ramping(
    remaining: int, *, possible: bool
) -> None:
    """One radian per second also needs time to accelerate and brake."""
    assert_that(
        Revolution(782, 1.09).possible(900, 900 + remaining),
        equal_to(possible),
        "The time budget did not account for the configured acceleration",
    )


def test_stale_odometry_ends_a_partial_turn() -> None:
    """Do not wait for the full deadline after losing physical feedback."""
    assert_that(
        Revolution(950, 1.83).expired(500_000_951, 2_500_000_000),
        equal_to(obj=True),
        "A missing odometry stream did not stop the turn",
    )
