"""Verify the camera bearing at an observed follow waypoint."""

from math import atan2, pi

from hamcrest import assert_that, close_to
from robocell_sim.ros.implementations.pose.goal import Goal
from robocell_sim.ros.messages import PoseStamped


def test_a_turning_waypoint_faces_the_cube_from_the_arrival_position() -> None:
    """A turning waypoint faces the cube from the arrival position."""
    seen = PoseStamped()
    seen.pose.position.x, seen.pose.position.y = 1.41, 0.83
    goal = Goal(lambda target, robot: (target[0], robot[1]))(seen, (0.32, 0.28))
    rotation = goal.pose.orientation
    assert_that(
        2 * atan2(rotation.z, rotation.w),
        close_to(pi / 2, 1e-8),
        "the arrival heading did not face the cube around the bend",
    )
