"""Reservation ordering at a paused simulation clock."""

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.reservation import Reservation


@pytest.mark.parametrize(
    "steps", [("claim", "hold", "scan"), ("claim", "travel", "hold", "scan")]
)
def test_one_scan_survives_a_hold_at_the_same_instant(
    steps: tuple[str, ...],
) -> None:
    """A same-tick withdrawal cannot hide an irreversible scan decision."""
    episode = b"X" * 16, 53, 4_200_000_000
    state = Reservation()
    for number, action in enumerate(steps):
        stamp = (
            2_100_000_000
            if action in {"hold", "scan"}
            else 2_000_000_000 + number
        )
        state = state.accept((episode, stamp, action, ()), episode[0], stamp)
    assert_that(
        state.status(2_100_000_000),
        equal_to((episode, "scan")),
        "A hold did not preserve the later scan request",
    )


def test_a_release_before_a_claim_fences_its_reservation() -> None:
    """A delayed claim cannot reserve the planner after it ended."""
    episode = b"X" * 16, 53, 4_200_000_000
    now = 2_100_000_000
    released = Reservation().accept(
        (episode, now, "release", ()), episode[0], now
    )
    delayed = released.accept((episode, now - 1, "claim", ()), episode[0], now)
    assert_that(
        delayed.status(now),
        equal_to(((), "")),
        "A delayed claim did not stay revoked",
    )
