"""Tests for detecting an odometry discrepancy and confirming recovery."""

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.recovery import (
    Match,
    Motion,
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


def test_a_delayed_transform_cannot_consume_the_pending_match() -> None:
    active = Recovery().trigger(11_750_000_000).acknowledge()
    match = active.match(12_000_000_000, 12_000_000_000, 37, 0)
    correction = (0.32, 0.04, 0.02)
    early = match.confirm(12_149_999_999, 12_010_000_000, correction)
    stale = early.confirm(12_150_000_000, 11_990_000_000, correction)
    fresh = stale.confirm(12_150_000_000, 12_010_000_000, correction)
    replay = fresh.confirm(12_200_000_000, 12_010_000_000, (2.1, 0.4, 0.3))
    assert_that(
        (early, stale, fresh.confirmations, replay),
        equal_to((match, match, (Match(37, 0, correction),), fresh)),
        "Recovery did not evaluate the delayed match exactly once",
    )


def test_new_matches_cannot_postpone_confirmation_of_an_earlier_one() -> None:
    active = Recovery().trigger(9_000_000_000).acknowledge()
    first = active.match(10_000_000_000, 10_000_000_000, 41, 0)
    second = first.match(10_100_000_000, 10_100_000_000, 0, 29)
    one = second.confirm(10_150_000_000, 10_010_000_000, (0.32, 0.04, 0.02))
    two = one.confirm(10_250_000_000, 10_110_000_000, (0.33, 0.05, 0.01))
    assert_that(
        (one.phase, two.requested, two.mode, two.acknowledge().mode),
        equal_to(("localization", "mapping", "localization", "mapping")),
        "Recovery did not respect confirmation and mapping deadlines",
    )


def test_stale_wheel_motion_cannot_release_an_impact() -> None:
    moving = Recovery().receive(Motion(1_100, 0.23, -0.02, (0.1, 0.3)))
    active = moving.request(1_200).acknowledge(1_300)
    stale = active.receive(Motion(1_199, 0.0, 0.0, (0.2, 0.4)))
    free = stale.receive(Motion(1_400, -0.14, 0.01, (0.3, 0.5)))
    assert_that(
        (
            stale.match(1_500, 1_450, 13, 0),
            free.match(1_500, 1_400, 18, 0),
            free.match(1_500, 1_401, 21, 0).due(150_001_500),
        ),
        equal_to((stale, free, True)),
        "Recovery did not wait for fresh evidence after impact release",
    )


def test_repeated_timestamps_and_references_cannot_confirm_recovery() -> None:
    active = Recovery().trigger(3_200).acknowledge(3_400)
    first = active.match(3_700, 3_600, 31, 0)
    duplicate = first.match(3_800, 3_600, 55, 0)
    repeated = duplicate.match(3_900, 3_700, 0, 31)
    one = repeated.confirm(150_003_700, 3_600, (0.32, 0.04, 0.02))
    two = one.confirm(150_003_900, 3_700, (0.33, 0.05, 0.01))
    assert_that(
        (active.match(3_500, 3_399, 4, 0), duplicate, two.phase),
        equal_to((active, first, "localization")),
        "Recovery did not reject duplicate or buffered evidence",
    )


def test_restarting_drops_pending_matches_and_previous_corrections() -> None:
    active = Recovery().trigger(12_000_000_000).acknowledge()
    first = active.observe(Match(9, 0, (0.32, 0.04, 0.02)))
    pending = first.match(36_950_000_000, 36_940_000_000, 0, 77)
    failed = pending.advance(37_100_000_000)
    retry = failed.trigger(37_200_000_000)
    assert_that(
        (
            failed.confirm(37_100_000_000, 37_010_000_000, (0.31, 0.04, 0.02)),
            retry.match(37_300_000_000, 37_010_000_000, 0, 77),
            retry.confirmations,
            retry.due(37_400_000_000),
        ),
        equal_to((failed, retry, (), False)),
        "Recovery did not clear expired evidence before the next attempt",
    )


def test_scans_require_a_loaded_map_and_a_new_baseline_after_turning() -> None:
    ranges = (1.42,) * 68
    start = Recovery().receive(Motion(1_000_000_000, 0.23, 0.03, (0.11, 0.2)))
    loaded = start.match(1_000_000_000, 998_000_000, 0, 0, nodes=4)
    baseline = loaded.scan(1_000_000_000, 1_000_000_000, ranges)
    turn = baseline.receive(Motion(1_500_000_000, 0.24, 0.21, (0.21, 0.2)))
    reset = turn.scan(1_500_000_000, 1_500_000_000, ranges)
    travel = reset.receive(Motion(2_100_000_000, 0.23, 0.03, (0.33, 0.2)))
    next_scan = travel.scan(2_100_000_000, 2_100_000_000, ranges)
    push = next_scan.receive(Motion(3_200_000_000, 0.22, 0.03, (0.49, 0.2)))
    blocked = push.scan(3_200_000_000, 3_200_000_000, ranges)
    assert_that(
        (start.scan(1_000_000_000, 1_000_000_000, ranges), next_scan.phase, blocked.phase),
        equal_to((start, "mapping", "entering")),
        "Recovery did not renew the scan baseline after turning",
    )


def test_one_transform_cannot_confirm_two_queued_references() -> None:
    active = Recovery().trigger(9_000_000_000).acknowledge()
    first = active.match(10_000_000_000, 10_000_000_000, 41, 0)
    second = first.match(10_100_000_000, 10_100_000_000, 0, 29)
    one = second.confirm(10_250_000_000, 10_090_000_000, (0.32, 0.04, 0.02))
    duplicate = one.confirm(10_300_000_000, 10_090_000_000, (0.32, 0.04, 0.02))
    fresh = duplicate.confirm(10_350_000_000, 10_310_000_000, (0.33, 0.05, 0.01))
    assert_that(
        (duplicate.phase, fresh.phase),
        equal_to(("localization", "leaving")),
        "Recovery did not wait for a distinct transform",
    )


def test_a_delayed_mapping_acknowledgement_cannot_revoke_failure() -> None:
    active = Recovery().trigger(11_000_000_000).acknowledge()
    first = active.observe(Match(41, 0, (0.32, 0.04, 0.02)))
    second = first.observe(Match(0, 29, (0.33, 0.05, 0.01)))
    failed = second.advance(36_000_000_001)
    assert_that(
        failed.acknowledge(36_200_000_000).failed,
        equal_to(obj=True),
        "Recovery did not preserve failure after a late mapping response",
    )


def test_an_inconsistent_correction_cannot_be_reused_for_another_reference() -> None:
    active = Recovery().trigger(9_000_000_000).acknowledge()
    first = active.match(10_000_000_000, 10_000_000_000, 41, 0)
    second = first.match(10_100_000_000, 10_100_000_000, 0, 29)
    third = second.match(10_200_000_000, 10_200_000_000, 0, 27)
    one = third.confirm(10_250_000_000, 10_090_000_000, (0.32, 0.04, 0.02))
    two = one.confirm(10_300_000_000, 10_190_000_000, (0.54, 0.04, 0.02))
    assert_that(
        two.confirm(10_350_000_000, 10_190_000_000, (0.54, 0.04, 0.02)),
        equal_to(two),
        "Recovery did not keep the pending match after a repeated transform",
    )


@pytest.mark.parametrize("stamp", [1_500_000_000, 1_420_000_000])
def test_an_old_scan_cannot_discard_the_slip_baseline(stamp: int) -> None:
    ranges = (1.39,) * 63
    loaded = Recovery().match(998_000_000, 982_000_000, 0, 0, nodes=5)
    start = loaded.receive(Motion(1_000_000_000, 0.21, 0.03, (0.12, 0.2)))
    baseline = start.scan(1_000_000_000, 1_000_000_000, ranges)
    moving = baseline.receive(Motion(1_500_000_000, 0.21, 0.02, (0.23, 0.2)))
    recent = moving.scan(1_500_000_000, 1_500_000_000, ranges)
    push = recent.receive(Motion(2_050_000_000, 0.21, 0.01, (0.34, 0.2)))
    delayed = push.scan(2_050_000_000, stamp, ranges)
    assert_that(
        delayed.scan(2_050_000_000, 2_050_000_000, ranges).phase,
        equal_to("entering"),
        "Recovery did not preserve the baseline across delayed scans",
    )


def test_rebroadcasts_cannot_confirm_superseded_references() -> None:
    """Wait for independent evidence before requesting mapping."""
    active = Recovery().trigger(9_000_000_000).acknowledge()
    first = active.match(10_000_000_000, 10_000_000_000, 41, 0)
    second = first.match(10_250_000_000, 10_250_000_000, 0, 29)
    correction = (0.32, 0.04, 0.02)
    one = second.confirm(10_400_000_000, 10_400_000_000, correction)
    replay = one.confirm(10_450_000_000, 10_450_000_000, correction)
    third = replay.match(10_500_000_000, 10_500_000_000, 53, 0)
    two = third.confirm(10_650_000_000, 10_540_000_000, (0.33, 0.05, 0.01))
    assert_that(
        (
            replay.confirmations,
            replay.phase,
            two.phase,
            two.acknowledge().mode,
        ),
        equal_to(
            ((Match(0, 29, correction),), "localization", "leaving", "mapping")
        ),
        "Recovery did not associate each correction with its own observation",
    )


def test_a_later_match_cannot_borrow_the_first_settling_deadline() -> None:
    """Keep ambiguous evidence pending until its own reference settles."""
    active = Recovery().trigger(9_000_000_000).acknowledge()
    first = active.match(10_000_000_000, 10_000_000_000, 41, 0)
    second = first.match(10_100_000_000, 10_100_000_000, 0, 29)
    assert_that(
        second.confirm(10_249_999_999, 10_120_000_000, (0.32, 0.04, 0.02)),
        equal_to(second),
        "Recovery did not wait for the later observation to settle",
    )


@pytest.mark.parametrize("value", [float("inf"), float("nan")])
def test_invalid_corrections_cannot_consume_a_reference(value: float) -> None:
    """Reject invalid evidence before recording the observation."""
    active = Recovery().trigger(9_000_000_000).acknowledge()
    first = active.match(10_000_000_000, 10_000_000_000, 41, 0)
    assert_that(
        first.confirm(10_250_000_000, 10_000_000_000, (0.32, 0.04, value)),
        equal_to(first),
        "Recovery did not reject a nonfinite correction",
    )


def test_a_buffered_reference_cannot_reuse_an_earlier_correction() -> None:
    """Discard a late observation covered by an existing correction."""
    active = Recovery().trigger(9_000_000_000).acknowledge()
    first = active.match(10_000_000_000, 10_000_000_000, 41, 0)
    one = first.confirm(10_400_000_000, 10_400_000_000, (0.32, 0.04, 0.02))
    buffered = one.match(10_450_000_000, 10_250_000_000, 0, 29)
    assert_that(
        buffered.confirm(10_600_000_000, 10_600_000_000, (0.32, 0.04, 0.02)),
        equal_to(one),
        "Recovery did not reject a delayed reference",
    )


def test_reordered_evidence_cannot_escape_its_attempt() -> None:
    """Replay delayed references across recovery attempts."""
    active = Recovery().trigger(310).acknowledge(520)
    first = active.match(790, 710, 11, 0)
    replay = first.match(802, 710, 19, 0).match(803, 704, 23, 0)
    settled = replay.confirm(150_000_790, 710, (0.32, 0.04, 0.02))
    second = settled.match(150_000_866, 150_000_834, 0, 29)
    leaving = second.confirm(300_000_866, 150_000_834, (0.35, 0.03, 0.01))
    ready = leaving.acknowledge(300_000_900)
    retry = ready.trigger(300_000_930).acknowledge(300_000_940)
    assert_that(
        (
            replay,
            settled.requested,
            leaving.requested,
            leaving.mode,
            ready.mode,
            retry.match(300_001_000, 150_000_834, 0, 29),
            retry.confirmations,
        ),
        equal_to(
            (
                first,
                "localization",
                "mapping",
                "localization",
                "mapping",
                retry,
                (),
            )
        ),
        "Recovery did not isolate delayed evidence across attempts",
    )


def test_a_buffered_correction_stays_with_its_source() -> None:
    """Keep distinct source transforms through delayed confirmation."""
    active = Recovery().trigger(930).acknowledge(941)
    first = active.match(999, 987, 37, 0, correction=(0.51, 0.01, 0.02))
    second = first.match(1034, 1026, 0, 29, correction=(0.32, 0.01, 0.02))
    one = second.confirm(150_001_035, 987)
    two = one.confirm(150_001_035, 1026)
    assert_that(
        (one.confirmations, two.phase),
        equal_to(((Match(37, 0, (0.51, 0.01, 0.02)),), "localization")),
        "Recovery did not retain the correction from each source",
    )
