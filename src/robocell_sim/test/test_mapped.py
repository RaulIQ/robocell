"""The observation history follows a single current map correction."""

from math import sqrt

from hamcrest import (
    assert_that,
    close_to,
    contains_exactly,
    equal_to,
    greater_than,
)
from robocell_sim.ros.implementations.pose.mapped import Mapped
from robocell_sim.ros.implementations.pose.planar import Planar
from robocell_sim.ros.messages import OccupancyGrid, Transform


def corridor() -> OccupancyGrid:
    """Build a straight corridor closed at both ends."""
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.width = 60
    grid.info.height = 15
    grid.info.resolution = 0.05
    grid.data = [100] * 60 + ([100] + [0] * 58 + [100]) * 13 + [100] * 60
    return grid


def test_a_frame_correction_moves_every_observation_together() -> None:
    """A rotated odometry track enters the corridor in map coordinates."""
    correction = Transform()
    correction.translation.x = 1.425
    correction.translation.y = 0.375
    correction.rotation.z = sqrt(0.5)
    correction.rotation.w = sqrt(0.5)
    history = (
        (1, (0.0, 0.25)),
        (300000001, (0.0, 0.125)),
        (600000001, (0.0, 0.0)),
    )
    reason, points, area = Mapped(corridor(), Planar(correction)).resolve(
        history, (0.5, 0.35)
    )
    assert_that(
        (reason, *points[0], (28, 7) in area),
        contains_exactly(
            equal_to("passage"),
            greater_than(2.5),
            close_to(0.375, 0.06),
            equal_to(obj=True),
        ),
        "The correction did not rotate all sightings into the same corridor",
    )


def test_a_capture_gap_cannot_establish_an_entrance() -> None:
    """The last position has no recent predecessor after a loss."""
    history = ((7, (0.31, 0.42)), (500000008, (0.92, 0.44)))
    assert_that(
        Mapped(corridor(), Planar(Transform())).resolve(history, (0.5, 0.35)),
        equal_to(("unknown", (), frozenset())),
        "The gap did not invalidate prior branch evidence",
    )


def test_an_invalid_map_resolution_cannot_create_a_route() -> None:
    """Reject an incomplete map before converting world distances."""
    grid = corridor()
    grid.info.resolution = 0.0
    assert_that(
        Mapped(grid, Planar(Transform())).resolve(
            ((7, (0.31, 0.42)), (177000007, (0.92, 0.44))), (0.5, 0.35)
        ),
        equal_to(("unknown", (), frozenset())),
        "Incomplete map metadata did not stop the search",
    )
