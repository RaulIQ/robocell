"""Tests for detecting an odometry discrepancy and confirming recovery."""

from hamcrest import assert_that, equal_to
from robocell_sim.recovery import blocked, confirmed


def test_unchanged_ranges_disagree_with_wheel_travel() -> None:
    """Confirm that stationary depth contradicts reported wheel travel."""
    assert_that(
        blocked([1.4] * 60, [1.405] * 60, 0.14),
        equal_to(obj=True),
        "stationary ranges cannot contradict wheel travel",
    )


def test_changed_ranges_allow_mapping_to_continue() -> None:
    """Reject a slip hypothesis while observed ranges change with motion."""
    assert_that(
        blocked([1.4] * 60, [1.52] * 60, 0.14),
        equal_to(obj=False),
        "consistent range changes cannot stop mapping",
    )


def test_invalid_ranges_cannot_confirm_slip() -> None:
    """Reject empty depth evidence instead of treating it as stationary."""
    assert_that(
        blocked([float("inf")] * 60, [float("inf")] * 60, 0.14),
        equal_to(obj=False),
        "invalid ranges cannot confirm slip",
    )


def test_consecutive_corrections_must_agree() -> None:
    """Reject inconsistent corrections before resuming mapping."""
    assert_that(
        confirmed((0.8, 0.02, 0.01), [(0.81, 0, 0.02), (0.4, 0, 0)]),
        equal_to(obj=False),
        "inconsistent corrections cannot resume mapping",
    )


def test_three_agreeing_corrections_can_resume_mapping() -> None:
    """Accept three stable map corrections after localization."""
    assert_that(
        confirmed((0.8, 0.02, 0.01), [(0.81, 0, 0.02), (0.79, 0.03, 0.01)]),
        equal_to(obj=True),
        "consistent corrections cannot resume mapping",
    )
