"""Tests for when an observation can still be used."""

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.detection.recent import Recent

from test.instant import Instant


def test_recent_rejects_delayed_and_future_frames() -> None:
    """Only timestamps within the configured age window are usable."""
    recent = Recent(Instant(12.5), 430_000_000, 0)
    assert_that(
        (
            recent(12_070_000_000),
            recent(12_069_999_999),
            recent(12_500_000_001),
        ),
        equal_to((True, False, False)),
        "the age window did not reject delayed and future observations",
    )


def test_recent_accepts_only_the_configured_clock_skew() -> None:
    """Sensor timestamps can slightly lead the node's clock within a limit."""
    recent = Recent(Instant(12.5), 430_000_000, 200_000_000)
    assert_that(
        (recent(12_700_000_000), recent(12_700_000_001)),
        equal_to((True, False)),
        "the clock skew window did not reject an excessive future timestamp",
    )


@pytest.mark.parametrize(
    ("age", "valid"),
    [
        (-10_001_000, False),
        (-10_000_001, False),
        (-10_000_000, True),
        (0, True),
        (500_000_000, True),
        (500_000_001, False),
        (500_001_000, False),
    ],
)
def test_a_paused_clock_preserves_capture_freshness(
    age: int, *, valid: bool
) -> None:
    """Repeated reads use only elapsed simulation time."""
    recent = Recent(Instant(12.37))
    capture = 12_370_000_000 - age
    assert_that(
        (recent(capture), recent(capture)),
        equal_to((valid, valid)),
        "The paused clock did not preserve observation freshness",
    )
