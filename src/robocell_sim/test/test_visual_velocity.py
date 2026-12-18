"""Tests for accepting visual velocity and relaxing wheel trust during slip."""

from hamcrest import assert_that, equal_to
from robocell_sim.visual_velocity import Velocity


def test_lost_or_weak_visual_tracking_cannot_supply_a_velocity() -> None:
    """Reject lost, weak, invalid and implausible observations."""
    assert_that(
        [
            Velocity(1.38, speed, 0.02, variance).trusted(
                0.13, inliers, lost=lost
            )
            for speed, variance, inliers, lost in (
                (0.18, 0.0002, 34, False),
                (0.18, 0.0002, 34, True),
                (0.18, 0.0002, 12, False),
                (float("nan"), 0.0002, 34, False),
                (0.18, 9999.0, 34, False),
                (2.31, 0.0002, 34, False),
            )
        ],
        equal_to([True, False, False, False, False, False]),
        "visual tracking did not reject an unreliable velocity",
    )


def test_stale_visual_evidence_cannot_downweight_the_wheels() -> None:
    """Restore wheel trust after the last good camera frame expires."""
    visual = [
        Velocity(4.21, 0.012, 0.031, 0.0002),
        Velocity(4.35, 0.01, 0.03, 0.0002),
    ]
    assert_that(
        Velocity(5.15, 0.27, 0.04, 8e-6).variance(visual),
        equal_to(8e-6),
        "wheel trust did not survive stale visual evidence",
    )


def test_two_fresh_stationary_frames_reduce_wheel_trust() -> None:
    """Hold less trust in encoders while independent frames show no travel."""
    assert_that(
        Velocity(4.63, 0.27, 0.02, 8e-6).variance(
            [
                Velocity(4.27, 0.02, 0.03, 0.0002),
                Velocity(4.43, -0.01, 0.02, 0.0001),
            ],
        ),
        equal_to(1.0),
        "wheel trust did not fall during sustained visual disagreement",
    )


def test_turning_cannot_activate_straight_line_slip_weighting() -> None:
    """Preserve the wheel measurement during a turn."""
    assert_that(
        Velocity(4.63, 0.21, -0.73, 8e-6).variance(
            [
                Velocity(4.27, 0.02, 0.03, 0.0002),
                Velocity(4.43, -0.01, 0.02, 0.0001),
            ],
        ),
        equal_to(8e-6),
        "wheel trust did not survive a turn",
    )


def test_slow_visual_frames_after_reacquisition_cannot_mimic_a_stop() -> None:
    """Preserve wheel trust for the recorded straight-drive measurement pair."""
    assert_that(
        Velocity(4.30, 0.129, 0.0, 7.1e-6).variance(
            [
                Velocity(4.092, 0.025, 0.012, 9e-6),
                Velocity(4.194, 0.053, -0.019, 2e-5),
            ],
        ),
        equal_to(7.1e-6),
        "wheel trust did not survive slow frames after reacquisition",
    )
