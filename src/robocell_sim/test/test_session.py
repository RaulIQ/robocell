"""Signal ownership during simulator startup and teardown."""

import secrets
import signal

import pytest
import rclpy
from hamcrest import assert_that, equal_to
from robocell_sim.ros.implementations.clock.session import session


def test_session_restores_its_callers_signal_handlers(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Return control of both shutdown signals after ROS closes."""
    monkeypatch.setenv(
        "ROS_DOMAIN_ID", str(secrets.SystemRandom().randint(0, 101))
    )
    signals = (signal.SIGINT, signal.SIGTERM)
    previous = tuple(map(signal.getsignal, signals))
    with session() as running:
        started = running() and rclpy.ok()
    assert_that(
        (started, rclpy.ok(), tuple(map(signal.getsignal, signals))),
        equal_to((True, False, previous)),
        "the simulator did not close ROS and restore both signal handlers",
    )
