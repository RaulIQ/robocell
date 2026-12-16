"""Tests for detecting an odometry discrepancy and confirming recovery."""

from hamcrest import assert_that, equal_to
from robocell_sim.recovery import (
    Match,
    Recovery,
    accepted,
    blocked,
    confirmed,
    released,
    retained,
)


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
        confirmed(
            Match(47, 0, (0.8, 0.02, 0.01)),
            [Match(0, 19, (0.4, 0, 0))],
        ),
        equal_to(obj=False),
        "inconsistent corrections cannot resume mapping",
    )


def test_two_agreeing_corrections_can_resume_mapping() -> None:
    """Accept two stable map corrections after localization."""
    assert_that(
        confirmed(
            Match(0, 47, (0.8, 0.02, 0.01)),
            [Match(0, 19, (0.79, 0.03, 0.01))],
        ),
        equal_to(obj=True),
        "consistent corrections cannot resume mapping",
    )


def test_rejected_frame_cannot_add_a_confirmation() -> None:
    """A stable transform can persist after a rejected match."""
    assert_that(
        accepted(17, 13, 0, 0),
        equal_to(obj=False),
        "a frame without a match counted toward recovery",
    )


def test_repeated_match_timestamp_cannot_add_a_confirmation() -> None:
    """Each confirming observation must be newer than the last."""
    assert_that(
        accepted(17, 17, 0, 84),
        equal_to(obj=False),
        "a repeated match counted toward recovery",
    )


def test_one_match_cannot_resume_mapping() -> None:
    """A second independent observation must confirm the correction."""
    assert_that(
        confirmed(Match(65, 0, (0.39, 0.02, -0.07)), []),
        equal_to(obj=False),
        "one match resumed mapping",
    )


def test_repeated_proximity_to_one_node_cannot_confirm_recovery() -> None:
    """Reproduce the two nearby matches from the inaccurate manual return."""
    assert_that(
        confirmed(
            Match(0, 155, (-0.7075, -0.5261, -0.0416)),
            [Match(0, 155, (-0.7147, -0.5228, -0.0216))],
        ),
        equal_to(obj=False),
        "repeated proximity to one node confirmed recovery",
    )


def test_two_methods_on_one_reference_cannot_confirm_the_wrong_pose() -> None:
    """Reject the same-node confirmation seen 38 cm from the simulated pose."""
    assert_that(
        confirmed(
            Match(8, 8, (-0.27510, 0.00039, -0.00073)),
            [Match(8, 0, (-0.27509, 0.00034, -0.00066))],
        ),
        equal_to(obj=False),
        "two methods on the same node confirmed an inaccurate pose",
    )


def test_a_second_node_can_confirm_a_repeated_loop_closure() -> None:
    """Accept an independent reference appearing alongside the repeated one."""
    assert_that(
        confirmed(
            Match(8, 19, (-0.65, 0.01, 0.0)),
            [Match(8, 0, (-0.64, 0.01, 0.0))],
        ),
        equal_to(obj=True),
        "a new proximity reference failed to confirm a consistent pose",
    )


def test_dropped_proximity_cannot_confirm_a_repeated_loop_closure() -> None:
    """Require a new match when a frame only repeats earlier evidence."""
    assert_that(
        confirmed(
            Match(loop=47, proximity=0, correction=(-0.64, -0.02, 0.01)),
            [Match(47, 19, (-0.65, -0.02, 0.01))],
        ),
        equal_to(obj=False),
        "a repeated loop closure confirmed recovery after losing proximity",
    )


def test_repeated_proximity_keeps_the_visual_reference_for_confirmation() -> None:
    """Preserve the global reference across an initially inconsistent scan."""
    reference = Match(7, 0, (-0.65, 0.02, 0.0))
    assert_that(
        confirmed(
            Match(0, 20, (-0.64, 0.02, 0.05)),
            [retained(Match(0, 20, (-0.62, 0.02, 0.09)), [reference])],
        ),
        equal_to(obj=True),
        "a repeated scan displaced the visual reference",
    )


def test_a_buffered_mapping_frame_cannot_confirm_post_impact_localization() -> None:
    """The mode acknowledgement establishes the earliest recovery observation."""
    assert_that(
        accepted(11_832_000_000, 13_550_000_000, 0, 22),
        equal_to(False),
        "a frame captured before the mode switch counted toward recovery",
    )


def test_wheels_still_pushing_into_the_pallet_cannot_release_home() -> None:
    """Matching reference nodes while the wheels keep slipping is premature."""
    assert_that(
        released(0.26, 0.24),
        equal_to(False),
        "continuing forward wheel travel released impact recovery",
    )


def test_reversing_after_impact_allows_fresh_localization_evidence() -> None:
    """Changing drive direction ends the original push into the obstacle."""
    assert_that(
        released(0.26, -0.18),
        equal_to(True),
        "reversing away from the pallet kept localization blocked",
    )


def test_recovery_timeout_counts_only_simulated_time() -> None:
    active = Recovery().trigger(3_940_000_000)
    paused = active.advance(3_940_000_000)
    assert_that(
        (paused.failed, paused.advance(28_940_000_001).failed),
        equal_to((False, True)),
        "recovery failed during a pause or missed its simulation deadline",
    )


def test_recovery_requires_confirmation_and_mapping_acknowledgement() -> None:
    active = Recovery().trigger(7_500_000_000).acknowledge()
    first = active.observe(Match(41, 0, (0.32, 0.04, 0.02)))
    second = first.observe(Match(0, 29, (0.33, 0.05, 0.01)))
    assert_that(
        (first.requested, second.requested, second.mode, second.acknowledge().mode),
        equal_to(("localization", "mapping", "localization", "mapping")),
        "recovery resumed mapping without two matches and acknowledgement",
    )
