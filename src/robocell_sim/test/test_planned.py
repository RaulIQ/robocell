"""Tests for verifying the configured CANopen supervision profile."""

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.motor.planned import heartbeat


def test_planned_verifies_the_configured_heartbeat_timeout(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Host verification accepts the same timeout configured in the drive."""
    monkeypatch.setenv("ROBOCELL_CAN_HEARTBEAT", "1000")
    assert_that(
        heartbeat(),
        equal_to(1000),
        "the host did not verify the configured heartbeat timeout",
    )
