"""Tests for target availability across intermittent camera failures."""

import pytest
from hamcrest import assert_that, empty, equal_to
from robocell_sim.ros.implementations.pose.sighted import Sighted, String

from test.instant import Instant
from test.kept import Kept


def test_sighted_keeps_a_fresh_target_after_a_rejected_frame() -> None:
    """One delayed frame cannot invalidate a recent transformed pose."""
    messages: list[object] = []
    Sighted(
        Instant(4.21),
        (Kept(messages), Kept([]), Kept([])),
        (17, lambda _: None, lambda _: None),
        [("detected", 4_020_000_000)],
    ).report("stale")
    assert_that(
        messages, empty(), "a delayed frame invalidated a fresh pose"
    )


def test_sighted_expires_a_target_when_valid_frames_stop() -> None:
    """The existing observation deadline still clears the sighting."""
    state = [("detected", 4_020_000_000)]
    Sighted(
        Instant(4.58),
        (Kept([]), Kept([]), Kept([])),
        (17, lambda _: None, lambda _: None),
        state,
    ).expire()
    assert_that(
        state[0][0], equal_to("stale"), "an expired pose stayed available"
    )


def test_loss_is_reported_without_publishing_a_marker_to_an_empty_topic() -> None:
    messages: list[object] = []
    Sighted(
        Instant(8.23),
        (Kept(messages), Kept(messages, ()), Kept([])),
        (13, lambda _: None, lambda _: None),
        [("detected", 7_000_000_000)],
    ).report("lost")
    assert_that(
        messages, equal_to([String(data="lost")]),
        "missing marker subscribers altered the loss report",
    )


@pytest.mark.parametrize(
    ("age", "status"),
    [
        (-10_000_001, "stale"),
        (-10_000_000, "detected"),
        (500_000_000, "detected"),
        (500_000_001, "stale"),
    ],
)
def test_detection_expires_outside_the_capture_window(
    age: int, status: str
) -> None:
    """A clock correction can move a sighting too far into the future."""
    state = [("detected", 8_230_000_000 - age)]
    Sighted(
        Instant(8.23),
        (Kept([]), Kept([]), Kept([])),
        (13, lambda _: None, lambda _: None),
        state,
    ).expire()
    assert_that(
        state[0][0],
        equal_to(status),
        "The reported detection did not reflect the capture age",
    )
