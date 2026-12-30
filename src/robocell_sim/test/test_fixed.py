"""Tests for a gyro offset held fixed after calibration."""

from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.imu.fixed import Fixed


def test_fixed_retains_the_offset_during_a_turn() -> None:
    """A learned offset cannot adapt to real angular motion."""
    assert_that(
        Fixed(((0.013, -0.007, 0.004), (1e-8,) * 3), 7.13, (2.0, 100, 0.003))
        .read((0.0, 0.0, 0.73), 7.17, still=False)
        .bias(),
        equal_to((0.013, -0.007, 0.004)),
        "turn did not retain the learned gyro offset",
    )


def test_rewinding_the_clock_starts_a_fresh_stationary_window() -> None:
    rate = (0.008, -0.003, 0.015)
    sample = Fixed(
        ((0.013, -0.007, 0.004), (1e-8,) * 3), 7.13, (0.013, 2, 0.003)
    ).read(rate, 0.03, still=True)
    assert_that(
        (sample.ready(), sample.read(rate, 0.05, still=True).bias()),
        equal_to((False, rate)),
        "The first sample after rewind did not start a new calibration",
    )
