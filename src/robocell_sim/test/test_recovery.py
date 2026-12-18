"""Tests for detecting an odometry discrepancy and confirming recovery."""

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.recovery import Recovery
from robocell_sim.reference_frame import ReferenceFrame
from robocell_sim.references import Match


def localizing(stamp: int) -> Recovery:
    """Start an attempt with an acknowledged localization request."""
    return Recovery().control().trigger(stamp).control().acknowledge()


def released(impact: float, speed: float) -> bool:
    """Check that references resume only after the impact ends."""
    moving = Recovery().receive((100, impact, 0.0, (0.2, 0.3)))
    active = (
        moving.control().trigger(140, manual=True).control().acknowledge(150)
    )
    return active.receive((170, speed, 0.0, (0.3, 0.3))).localization().ready()


def observe(state: Recovery, observation: Match) -> Recovery:
    """Settle an independent reference at the next simulation instant."""
    stamp = state.status().timing()[1] + 1
    loop, proximity, correction = observation
    pending = state.localization().match(
        stamp, ReferenceFrame(stamp, (loop, proximity))
    )
    return pending.localization().confirm(
        stamp + 150_000_000, stamp, correction
    )[0]


def test_wheels_still_pushing_into_the_pallet_cannot_release_home() -> None:
    """Matching reference nodes while the wheels keep slipping is premature."""
    assert_that(
        released(0.26, 0.24),
        equal_to(obj=False),
        "forward travel did not keep impact recovery active",
    )


def test_reversing_after_impact_allows_fresh_localization_evidence() -> None:
    """Changing drive direction ends the original push into the obstacle."""
    assert_that(
        released(0.26, -0.18),
        equal_to(obj=True),
        "reversing away from the pallet did not release localization",
    )


def test_recovery_timeout_counts_only_simulated_time() -> None:
    """Recovery timeout counts only simulated time."""
    active = Recovery().control().trigger(3_940_000_000)
    paused = active.control().advance(3_940_000_000)
    assert_that(
        (
            paused.status().stage()[1],
            paused.control().advance(28_940_000_001).status().stage()[1],
        ),
        equal_to((False, True)),
        "recovery did not respect the simulation deadline",
    )


def test_recovery_requires_confirmation_and_mapping_acknowledgement() -> None:
    """Recovery requires confirmation and mapping acknowledgement."""
    active = localizing(7_500_000_000)
    first = observe(active, (41, 0, (0.32, 0.04, 0.02)))
    second = observe(first, (0, 29, (0.33, 0.05, 0.01)))
    assert_that(
        (
            first.status().modes()[1],
            second.status().modes()[1],
            second.status().modes()[0],
            second.control().acknowledge().status().modes()[0],
        ),
        equal_to(("localization", "mapping", "localization", "mapping")),
        "mapping did not wait for two matches and acknowledgement",
    )


def test_a_delayed_transform_cannot_consume_the_pending_match() -> None:
    """A delayed transform cannot consume the pending match."""
    active = localizing(11_750_000_000)
    match = active.localization().match(
        12_000_000_000, ReferenceFrame(12_000_000_000, (37, 0))
    )
    correction = (0.32, 0.04, 0.02)
    early = match.localization().confirm(
        12_149_999_999, 12_010_000_000, correction
    )[0]
    stale = early.localization().confirm(
        12_150_000_000, 11_990_000_000, correction
    )[0]
    fresh = stale.localization().confirm(
        12_150_000_000, 12_010_000_000, correction
    )[0]
    replay = fresh.localization().confirm(
        12_200_000_000, 12_010_000_000, (2.1, 0.4, 0.3)
    )[0]
    assert_that(
        (early, stale, fresh.localization().history()[1], replay),
        equal_to((match, match, ((37, 0, correction),), fresh)),
        "Recovery did not evaluate the delayed match exactly once",
    )


def test_new_matches_cannot_postpone_confirmation_of_an_earlier_one() -> None:
    """New matches cannot postpone confirmation of an earlier one."""
    active = localizing(9_000_000_000)
    first = active.localization().match(
        10_000_000_000, ReferenceFrame(10_000_000_000, (41, 0))
    )
    second = first.localization().match(
        10_100_000_000, ReferenceFrame(10_100_000_000, (0, 29))
    )
    one = second.localization().confirm(
        10_150_000_000, 10_010_000_000, (0.32, 0.04, 0.02)
    )[0]
    two = one.localization().confirm(
        10_250_000_000, 10_110_000_000, (0.33, 0.05, 0.01)
    )[0]
    assert_that(
        (
            one.status().stage()[0],
            two.status().modes()[1],
            two.status().modes()[0],
            two.control().acknowledge().status().modes()[0],
        ),
        equal_to(("localization", "mapping", "localization", "mapping")),
        "Recovery did not respect confirmation and mapping deadlines",
    )


def test_stale_wheel_motion_cannot_release_an_impact() -> None:
    """Stale wheel motion cannot release an impact."""
    moving = Recovery().receive((1_100, 0.23, -0.02, (0.1, 0.3)))
    active = (
        moving.control()
        .trigger(1_200, manual=True)
        .control()
        .acknowledge(1_300)
    )
    stale = active.receive((1_199, 0.0, 0.0, (0.2, 0.4)))
    free = stale.receive((1_400, -0.14, 0.01, (0.3, 0.5)))
    assert_that(
        (
            stale.localization().match(1_500, ReferenceFrame(1_450, (13, 0))),
            free.localization().match(1_500, ReferenceFrame(1_400, (18, 0))),
            bool(
                free.localization()
                .match(1_500, ReferenceFrame(1_401, (21, 0)))
                .localization()
                .oldest(150_001_500)
            ),
        ),
        equal_to((stale, free, True)),
        "Recovery did not wait for fresh evidence after impact release",
    )


def test_repeated_timestamps_and_references_cannot_confirm_recovery() -> None:
    """Repeated timestamps and references cannot confirm recovery."""
    active = Recovery().control().trigger(3_200).control().acknowledge(3_400)
    first = active.localization().match(3_700, ReferenceFrame(3_600, (31, 0)))
    duplicate = first.localization().match(
        3_800, ReferenceFrame(3_600, (55, 0))
    )
    repeated = duplicate.localization().match(
        3_900, ReferenceFrame(3_700, (0, 31))
    )
    one = repeated.localization().confirm(
        150_003_700, 3_600, (0.32, 0.04, 0.02)
    )[0]
    two = one.localization().confirm(150_003_900, 3_700, (0.33, 0.05, 0.01))[0]
    assert_that(
        (
            active.localization().match(3_500, ReferenceFrame(3_399, (4, 0))),
            duplicate,
            two.status().stage()[0],
        ),
        equal_to((active, first, "localization")),
        "Recovery did not reject duplicate or buffered evidence",
    )


def test_restarting_drops_pending_matches_and_previous_corrections() -> None:
    """Restarting drops pending matches and previous corrections."""
    active = localizing(12_000_000_000)
    first = observe(active, (9, 0, (0.32, 0.04, 0.02)))
    pending = first.localization().match(
        36_950_000_000, ReferenceFrame(36_940_000_000, (0, 77))
    )
    failed = pending.control().advance(37_100_000_000)
    retry = failed.control().trigger(37_200_000_000)
    assert_that(
        (
            failed.localization().confirm(
                37_100_000_000, 37_010_000_000, (0.31, 0.04, 0.02)
            )[0],
            retry.localization().match(
                37_300_000_000, ReferenceFrame(37_010_000_000, (0, 77))
            ),
            retry.localization().history()[1],
            bool(retry.localization().oldest(37_400_000_000)),
        ),
        equal_to((failed, retry, (), False)),
        "Recovery did not clear expired evidence before the next attempt",
    )


def test_scans_require_a_loaded_map_and_a_new_baseline_after_turning() -> None:
    """Scans require a loaded map and a new baseline after turning."""
    ranges = (1.42,) * 68
    start = Recovery().receive((1_000_000_000, 0.23, 0.03, (0.11, 0.2)))
    loaded = start.localization().match(
        1_000_000_000, ReferenceFrame(998_000_000, (0, 0)), nodes=4
    )
    baseline = loaded.scan(1_000_000_000, 1_000_000_000, ranges)[0]
    reset = baseline.receive((1_500_000_000, 0.24, 0.21, (0.21, 0.2))).scan(
        1_500_000_000, 1_500_000_000, ranges
    )[0]
    next_scan = reset.receive((2_100_000_000, 0.23, 0.03, (0.33, 0.2))).scan(
        2_100_000_000, 2_100_000_000, ranges
    )[0]
    push = next_scan.receive((3_200_000_000, 0.22, 0.03, (0.49, 0.2)))
    blocked = push.scan(3_200_000_000, 3_200_000_000, ranges)[0]
    assert_that(
        (
            start.scan(1_000_000_000, 1_000_000_000, ranges)[0],
            next_scan.status().stage()[0],
            blocked.status().stage()[0],
        ),
        equal_to((start, "mapping", "entering")),
        "Recovery did not renew the scan baseline after turning",
    )


def test_one_transform_cannot_confirm_two_queued_references() -> None:
    """One transform cannot confirm two queued references."""
    active = localizing(9_000_000_000)
    first = active.localization().match(
        10_000_000_000, ReferenceFrame(10_000_000_000, (41, 0))
    )
    second = first.localization().match(
        10_100_000_000, ReferenceFrame(10_100_000_000, (0, 29))
    )
    one = second.localization().confirm(
        10_250_000_000, 10_090_000_000, (0.32, 0.04, 0.02)
    )[0]
    duplicate = one.localization().confirm(
        10_300_000_000, 10_090_000_000, (0.32, 0.04, 0.02)
    )[0]
    fresh = duplicate.localization().confirm(
        10_350_000_000, 10_310_000_000, (0.33, 0.05, 0.01)
    )[0]
    assert_that(
        (duplicate.status().stage()[0], fresh.status().stage()[0]),
        equal_to(("localization", "leaving")),
        "Recovery did not wait for a distinct transform",
    )


def test_a_delayed_mapping_acknowledgement_cannot_revoke_failure() -> None:
    """A delayed mapping acknowledgement cannot revoke failure."""
    active = localizing(11_000_000_000)
    first = observe(active, (41, 0, (0.32, 0.04, 0.02)))
    second = observe(first, (0, 29, (0.33, 0.05, 0.01)))
    failed = second.control().advance(36_000_000_001)
    assert_that(
        failed.control().acknowledge(36_200_000_000).status().stage()[1],
        equal_to(obj=True),
        "Recovery did not preserve failure after a late mapping response",
    )


def test_an_inconsistent_correction_cannot_be_reused() -> None:
    """Do not reuse an inconsistent correction for a new reference."""
    active = localizing(9_000_000_000)
    first = active.localization().match(
        10_000_000_000, ReferenceFrame(10_000_000_000, (41, 0))
    )
    second = first.localization().match(
        10_100_000_000, ReferenceFrame(10_100_000_000, (0, 29))
    )
    third = second.localization().match(
        10_200_000_000, ReferenceFrame(10_200_000_000, (0, 27))
    )
    one = third.localization().confirm(
        10_250_000_000, 10_090_000_000, (0.32, 0.04, 0.02)
    )[0]
    two = one.localization().confirm(
        10_300_000_000, 10_190_000_000, (0.54, 0.04, 0.02)
    )[0]
    assert_that(
        two.localization().confirm(
            10_350_000_000, 10_190_000_000, (0.54, 0.04, 0.02)
        )[0],
        equal_to(two),
        "Recovery did not keep the pending match after a repeated transform",
    )


@pytest.mark.parametrize("stamp", [1_500_000_000, 1_420_000_000])
def test_an_old_scan_cannot_discard_the_slip_baseline(stamp: int) -> None:
    """An old scan cannot discard the slip baseline."""
    ranges = (1.39,) * 63
    loaded = (
        Recovery()
        .localization()
        .match(998_000_000, ReferenceFrame(982_000_000, (0, 0)), nodes=5)
    )
    start = loaded.receive((1_000_000_000, 0.21, 0.03, (0.12, 0.2)))
    baseline = start.scan(1_000_000_000, 1_000_000_000, ranges)[0]
    moving = baseline.receive((1_500_000_000, 0.21, 0.02, (0.23, 0.2)))
    recent = moving.scan(1_500_000_000, 1_500_000_000, ranges)[0]
    push = recent.receive((2_050_000_000, 0.21, 0.01, (0.34, 0.2)))
    delayed = push.scan(2_050_000_000, stamp, ranges)[0]
    assert_that(
        delayed.scan(2_050_000_000, 2_050_000_000, ranges)[0]
        .status()
        .stage()[0],
        equal_to("entering"),
        "Recovery did not preserve the baseline across delayed scans",
    )


def test_rebroadcasts_cannot_confirm_superseded_references() -> None:
    """Wait for independent evidence before requesting mapping."""
    active = localizing(9_000_000_000)
    first = active.localization().match(
        10_000_000_000, ReferenceFrame(10_000_000_000, (41, 0))
    )
    second = first.localization().match(
        10_250_000_000, ReferenceFrame(10_250_000_000, (0, 29))
    )
    correction = (0.32, 0.04, 0.02)
    one = second.localization().confirm(
        10_400_000_000, 10_400_000_000, correction
    )[0]
    replay = one.localization().confirm(
        10_450_000_000, 10_450_000_000, correction
    )[0]
    third = replay.localization().match(
        10_500_000_000, ReferenceFrame(10_500_000_000, (53, 0))
    )
    two = third.localization().confirm(
        10_650_000_000, 10_540_000_000, (0.33, 0.05, 0.01)
    )[0]
    assert_that(
        (
            replay.localization().history()[1],
            replay.status().stage()[0],
            two.status().stage()[0],
            two.control().acknowledge().status().modes()[0],
        ),
        equal_to(
            (((0, 29, correction),), "localization", "leaving", "mapping")
        ),
        "Recovery did not associate each correction with its own observation",
    )


def test_a_later_match_cannot_borrow_the_first_settling_deadline() -> None:
    """Keep ambiguous evidence pending until its own reference settles."""
    active = localizing(9_000_000_000)
    first = active.localization().match(
        10_000_000_000, ReferenceFrame(10_000_000_000, (41, 0))
    )
    second = first.localization().match(
        10_100_000_000, ReferenceFrame(10_100_000_000, (0, 29))
    )
    assert_that(
        second.localization().confirm(
            10_249_999_999, 10_120_000_000, (0.32, 0.04, 0.02)
        )[0],
        equal_to(second),
        "Recovery did not wait for the later observation to settle",
    )


@pytest.mark.parametrize("value", [float("inf"), float("nan")])
def test_invalid_corrections_cannot_consume_a_reference(value: float) -> None:
    """Reject invalid evidence before recording the observation."""
    active = localizing(9_000_000_000)
    first = active.localization().match(
        10_000_000_000, ReferenceFrame(10_000_000_000, (41, 0))
    )
    assert_that(
        first.localization().confirm(
            10_250_000_000, 10_000_000_000, (0.32, 0.04, value)
        )[0],
        equal_to(first),
        "Recovery did not reject a nonfinite correction",
    )


def test_a_buffered_reference_cannot_reuse_an_earlier_correction() -> None:
    """Discard a late observation covered by an existing correction."""
    active = localizing(9_000_000_000)
    first = active.localization().match(
        10_000_000_000, ReferenceFrame(10_000_000_000, (41, 0))
    )
    one = first.localization().confirm(
        10_400_000_000, 10_400_000_000, (0.32, 0.04, 0.02)
    )[0]
    buffered = one.localization().match(
        10_450_000_000, ReferenceFrame(10_250_000_000, (0, 29))
    )
    assert_that(
        buffered.localization().confirm(
            10_600_000_000, 10_600_000_000, (0.32, 0.04, 0.02)
        )[0],
        equal_to(one),
        "Recovery did not reject a delayed reference",
    )


def test_reordered_evidence_cannot_escape_its_attempt() -> None:
    """Replay delayed references across recovery attempts."""
    active = Recovery().control().trigger(310).control().acknowledge(520)
    first = active.localization().match(790, ReferenceFrame(710, (11, 0)))
    replay = (
        first.localization()
        .match(802, ReferenceFrame(710, (19, 0)))
        .localization()
        .match(803, ReferenceFrame(704, (23, 0)))
    )
    settled = replay.localization().confirm(
        150_000_790, 710, (0.32, 0.04, 0.02)
    )[0]
    second = settled.localization().match(
        150_000_866, ReferenceFrame(150_000_834, (0, 29))
    )
    leaving = second.localization().confirm(
        300_000_866, 150_000_834, (0.35, 0.03, 0.01)
    )[0]
    ready = leaving.control().acknowledge(300_000_900)
    retry = (
        ready.control().trigger(300_000_930).control().acknowledge(300_000_940)
    )
    assert_that(
        (
            replay,
            settled.status().modes()[1],
            leaving.status().modes()[1],
            leaving.status().modes()[0],
            ready.status().modes()[0],
            retry.localization().match(
                300_001_000, ReferenceFrame(150_000_834, (0, 29))
            ),
            retry.localization().history()[1],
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
    active = Recovery().control().trigger(930).control().acknowledge(941)
    first = active.localization().match(
        999, ReferenceFrame(987, (37, 0)), correction=(0.51, 0.01, 0.02)
    )
    second = first.localization().match(
        1034, ReferenceFrame(1026, (0, 29)), correction=(0.32, 0.01, 0.02)
    )
    one = second.localization().confirm(150_001_035, 987)[0]
    two = one.localization().confirm(150_001_035, 1026)[0]
    assert_that(
        (one.localization().history()[1], two.status().stage()[0]),
        equal_to((((37, 0, (0.51, 0.01, 0.02)),), "localization")),
        "Recovery did not retain the correction from each source",
    )
