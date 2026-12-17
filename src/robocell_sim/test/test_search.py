"""Viewpoint selection and expiry on the simulation clock."""

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.search import Search


def test_search_expires_once_before_the_first_map() -> None:
    seen = Search(1_000_000_000).remember(10_000_000_000, (2.31, -0.75))
    waiting, first = seen.advance(10_600_000_000, mapped=False)
    expired, second = waiting.advance(11_000_000_000, mapped=False)
    _, last = expired.advance(12_400_000_000, mapped=True)
    assert_that(
        (first, second, last),
        equal_to(("wait", "expire", "wait")),
        "Search did not expire once before the first map",
    )


def test_a_map_before_expiry_allows_a_viewpoint_only_after_target_loss() -> None:
    seen = Search(1_300_000_000).remember(3_200_000_000, (-0.37, 1.98))
    assert_that(
        (
            seen.advance(3_700_000_000, mapped=True)[1],
            seen.advance(3_710_000_000, mapped=False)[1],
            seen.advance(3_810_000_000, mapped=True)[1],
        ),
        equal_to(("follow", "wait", "viewpoint")),
        "Search did not wait for both a map and target loss",
    )


def test_rejection_and_paused_time_cannot_extend_the_original_deadline() -> None:
    seen = Search(1_100_000_000).remember(4_000_000_000, (2.31, -0.75))
    blocked = seen.reject(4_701_000_000, (-0.32, 1.13))
    paused, action = blocked.advance(5_099_999_999, mapped=True)
    again, repeated = paused.advance(5_099_999_999, mapped=True)
    expired, end = again.advance(5_100_000_000, mapped=True)
    assert_that(
        (again.rejected, action, repeated, end, expired),
        equal_to(
            (
                ((-0.32, 1.13),),
                "viewpoint",
                "viewpoint",
                "expire",
                Search(1_100_000_000),
            )
        ),
        "Search did not clear its evidence at the original deadline",
    )


def test_reacquisition_resumes_follow_and_discards_delayed_rejections() -> None:
    seen = Search(1_200_000_000).remember(3_400_000_000, (-0.37, 1.98))
    rejected = seen.reject(4_070_000_000, (0.32, -0.43))
    found = rejected.remember(4_390_000_000, (-0.49, 1.91))
    resumed = found.reject(4_120_000_000, (0.32, -0.43))
    assert_that(
        (resumed.rejected, resumed.advance(4_600_000_000, mapped=False)[1]),
        equal_to(((), "follow")),
        "Follow did not resume after reacquisition",
    )


def test_stopping_prevents_the_old_trail_from_reaching_the_next_session() -> None:
    seen = Search(1_200_000_000).remember(3_400_000_000, (-0.37, 1.98))
    stopped = seen.reject(4_020_000_000, (0.32, -0.43)).stop()
    restarted = stopped.remember(4_240_000_000, (0.35, 1.18))
    assert_that(
        (stopped.advance(4_600_000_000, mapped=True)[1], restarted),
        equal_to(("wait", Search(1_200_000_000).remember(4_240_000_000, (0.35, 1.18)))),
        "Stop did not clear the previous search session",
    )


def test_only_the_latest_track_survives_a_burst_of_sightings() -> None:
    seen = Search(2_900_000_000)
    for index in range(71):
        seen = seen.remember(index * 20_000_000, (index * 0.13, 0.83))
    delayed = seen.remember(1_090_000_000, (2.31, -0.75))
    assert_that(
        (len(delayed.history), len(delayed.trail), delayed.history[-1][0]),
        equal_to((64, 40, 1_400_000_000)),
        "Search did not retain the latest track within its limits",
    )


def test_distant_history_expires_while_a_short_step_preserves_the_trail() -> None:
    seen = Search(2_700_000_000).remember(3_100_000_000, (0.32, 1.77))
    recent = seen.remember(4_600_000_001, (0.36, 1.79))
    assert_that(
        (recent.history, recent.trail),
        equal_to((((4_600_000_001, (0.36, 1.79)),), ((0.32, 1.77),))),
        "Search did not trim old history or skip a short trail step",
    )


@pytest.mark.parametrize(
    ("age", "action"),
    [
        (-10_000_001, "wait"),
        (-10_000_000, "follow"),
        (500_000_000, "follow"),
        (500_000_001, "viewpoint"),
    ],
)
def test_search_follows_only_fresh_observations(age: int, action: str) -> None:
    """A future observation beyond clock skew cannot trigger navigation."""
    seen = Search(2_170_000_000).remember(3_141_000_000, (-0.37, 1.98))
    assert_that(
        seen.advance(3_141_000_000 + age, mapped=True)[1],
        equal_to(action),
        "Search did not respect the observation age limits",
    )
