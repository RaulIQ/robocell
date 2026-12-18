"""Tests for the simulated target in odometry and map frames."""

from math import dist

from hamcrest import assert_that, close_to, equal_to
from robocell_sim.ros.implementations.pose.cube import Cube


def test_target_marker_accounts_for_robot_motion() -> None:
    """A fixed cube moves in the robot frame as the robot moves."""
    cube = (-0.53, -2.41, 0.7)
    before = Cube(cube).marker((-2.13, -2.57, 1.57), 3.2)
    after = Cube(cube).marker((-1.89, -2.25, 1.57), 3.4)
    assert_that(
        dist(
            (before.pose.position.x, before.pose.position.y),
            (after.pose.position.x, after.pose.position.y),
        ),
        close_to(0.4, 1e-10),
        "the displayed marker did not account for the robot's displacement",
    )


def test_target_marker_uses_the_robot_frame_at_acquisition() -> None:
    """RViz can apply the robot transform for the matching simulation step."""
    sample = Cube((1.3, -0.5, 0.8)).marker((-0.5, 1.2, 0.3), 4.25)
    assert_that(
        (
            sample.header.frame_id,
            sample.header.stamp.sec,
            sample.header.stamp.nanosec,
        ),
        equal_to(("base_footprint", 4, 250_000_000)),
        "the marker did not identify the robot frame and sample time",
    )
