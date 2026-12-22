"""Camera bearings for reachable views of the missing target."""

from math import atan2

from hamcrest import assert_that, close_to, contains_exactly, equal_to
from robocell_sim.robot.implementations.following.sightline import Sightline
from robocell_sim.robot.implementations.following.viewpoint import Vantage


def test_a_retry_faces_the_projection_from_the_new_frontier() -> None:
    """A rejected frontier shifts the camera off the observed track."""
    cells = [-1] * 961
    for row in range(10, 14):
        cells[row * 31 + 1 : row * 31 + 8] = [0] * 7
    sightline = Sightline(
        Vantage(cells, 31, 0.1, ((7, 12),)),
        lambda point: (round(point[0] * 10), round(point[1] * 10)),
        lambda cell: (cell[0] / 10, cell[1] / 10),
    )
    ((point, angle),) = sightline((0.2, 1.2), ((2.3, 1.2), (2.6, 1.2)))
    assert_that(
        (*point, angle),
        contains_exactly(0.6, 1.0, close_to(atan2(0.2, 2.7), 1e-8)),
        "The new frontier did not face the projected track",
    )


def test_a_coincident_robot_and_track_cannot_offer_a_view() -> None:
    """A zero displacement from both origins has no bearing."""
    sightline = Sightline(
        Vantage((0,) * 49, 7, 1.0),
        lambda point: (round(point[0]), round(point[1])),
        lambda cell: cell,
    )
    assert_that(
        sightline((3.0, 4.0), ((3.0, 4.0), (3.0, 4.0))),
        equal_to(()),
        "The search did not reject a coincident track",
    )
