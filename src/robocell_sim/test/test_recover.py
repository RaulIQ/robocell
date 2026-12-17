"""Steady time bounds recovery service waits while simulation is paused."""

from concurrent.futures import Future

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.recover import Pending


@pytest.mark.parametrize(
    ("now", "expected"), [(142.25, "pending"), (142.251, "timeout")]
)
def test_a_service_cannot_wait_past_five_seconds(
    now: float, expected: str
) -> None:
    """Check the wall clock limit without advancing simulation time."""
    assert_that(
        Pending(Future(), 137.25)(now),
        equal_to(expected),
        "The mode request did not respect its steady clock deadline",
    )
