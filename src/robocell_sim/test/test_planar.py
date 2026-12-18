"""Tests for converting navigation points between frames."""

from math import dist, sqrt

from hamcrest import assert_that, close_to
from robocell_sim.ros.implementations.pose.planar import Planar
from robocell_sim.ros.messages import Transform


def test_a_translated_quarter_turn_can_be_reversed() -> None:
    """Inverse rotation follows translation removal."""
    transform = Transform()
    transform.translation.x = -1.37
    transform.translation.y = 2.43
    transform.rotation.z = sqrt(0.5)
    transform.rotation.w = sqrt(0.5)
    assert_that(
        dist(Planar(transform).inverse((-1.87, 2.64)), (0.21, 0.5)),
        close_to(0.0, 1e-10),
        "The inverse transform did not restore the original point",
    )
