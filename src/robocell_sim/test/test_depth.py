"""Check depth evidence during recovery."""

from hamcrest import assert_that, equal_to
from robocell_sim.depth import Depth


def test_unchanged_ranges_disagree_with_wheel_travel() -> None:
    """Confirm that stationary depth contradicts reported wheel travel."""
    assert_that(
        Depth([1.4] * 60).blocked([1.405] * 60, 0.14),
        equal_to(obj=True),
        "stationary ranges cannot contradict wheel travel",
    )


def test_changed_ranges_allow_mapping_to_continue() -> None:
    """Reject a slip hypothesis while observed ranges change with motion."""
    assert_that(
        Depth([1.4] * 60).blocked([1.52] * 60, 0.14),
        equal_to(obj=False),
        "consistent range changes cannot stop mapping",
    )


def test_invalid_ranges_cannot_confirm_slip() -> None:
    """Reject empty depth evidence instead of treating it as stationary."""
    assert_that(
        Depth([float("inf")] * 60).blocked([float("inf")] * 60, 0.14),
        equal_to(obj=False),
        "invalid ranges cannot confirm slip",
    )
