"""Stand on the observed side of an opening after nearby views fail."""

from math import atan2

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.continuation import (
    Continuation,
)
from robocell_sim.robot.implementations.following.floor import Floor
from robocell_sim.robot.implementations.following.lookout import Lookout


def partition(offset: int) -> list[int]:
    """Reveal a strip beside a wall with a diagonal frontier ahead."""
    cells = [-1] * (75 * 47)
    for y in range(13, 24):
        cells[y * 75 + 11 : y * 75 + 64] = [0] * 53
    cells[75 * 12 + 11 : 75 * 12 + 64] = [100] * 53
    cells[75 * 24 + 11 : 75 * 24 + 50 + offset] = [100] * (39 + offset)
    for y, x in enumerate((50, 52, 54, 57, 61), 24):
        cells[75 * y + x + offset : 75 * y + 64] = [0] * (64 - x - offset)
    for y in range(12, 30):
        cells[75 * y + 64] = 100
    return cells


@pytest.mark.parametrize("offset", [-1, 0, 1])
@pytest.mark.parametrize("robot", [(33, 18), (34, 19)])
def test_the_wall_leaves_an_observation_before_the_opening(
    offset: int, robot: tuple[int, int]
) -> None:
    """A safe approach remains after previous observation goals were retired."""
    floor = Floor(partition(offset), 75)
    lookout = Lookout(floor, 0.05, robot)
    trail = ((29, 30), (34, 30))
    reason, points, area = lookout.observe(trail, lookout.reached())
    model = Continuation((), (), 0.53, ((1.7, 0.95), (1.95, 0.95)))
    choices = model.candidates(tuple((x * 0.05, y * 0.05) for x, y in points))
    retired = 2.15
    assert_that(
        (
            reason,
            bool(choices),
            all(retired < x < (50 + offset) * 0.05 for x, _ in choices),
            all(p in area for p in points),
        ),
        equal_to(("observation", True, True, True)),
        "The wall did not leave a reachable view before the opening",
    )


@pytest.mark.parametrize("position", [(45, 19), (48, 19), (56, 21)])
def test_the_view_faces_the_visible_boundary(position: tuple[int, int]) -> None:
    """The bearing can differ substantially from the old direction."""
    floor = Floor(partition(0), 75)
    lookout = Lookout(floor, 0.05, (33, 18))
    minimum = 0.4
    focus = lookout.focus(position, ((29, 30), (34, 30)), lookout.reached())
    assert_that(
        [
            (
                x in range(54, 59),
                y in range(26, 28),
                floor.clear(position, (x, y), known=True),
                round(atan2(y - position[1], x - position[0]), 1) > minimum,
            )
            for x, y in focus
        ],
        equal_to([(True, True, True, True)]),
        "The view did not face the middle of the visible frontier",
    )


def test_a_wall_cannot_authorize_travel_to_a_disconnected_view() -> None:
    """A gap in known floor separates the observation from the robot."""
    cells = partition(0)
    for y in range(13, 24):
        cells[y * 75 + 41] = -1
    lookout = Lookout(Floor(cells, 75), 0.05, (33, 19))
    assert_that(
        lookout.observe(((29, 30), (34, 30)), lookout.reached())[1],
        equal_to(()),
        "An unknown gap did not prevent travel",
    )


def test_separated_openings_cannot_choose_an_arm() -> None:
    """A second independent opening must leave the choice unresolved."""
    cells = partition(0)
    cells[75 * 24 + 43 : 75 * 24 + 46] = [-1] * 3
    lookout = Lookout(Floor(cells, 75), 0.05, (33, 19))
    assert_that(
        lookout.observe(((29, 30), (34, 30)), lookout.reached())[1],
        equal_to(()),
        "The two openings did not prevent entry into one arm",
    )


def test_gaps_in_a_wall_cannot_hide_a_connected_opening() -> None:
    """Sparse holes do not obscure a single continuous boundary ahead."""
    cells = partition(0)
    cells[75 * 24 + 50 : 75 * 24 + 64] = [-1] * 14
    for x in (41, 42, 45, 46, 48):
        cells[75 * 24 + x] = -1
    lookout = Lookout(Floor(cells, 75), 0.05, (13, 23))
    trail = ((29, 30), (34, 30))
    reason, points, area = lookout.observe(trail, lookout.reached())
    assert_that(
        (reason, (34, 19) in points, lookout.focus((34, 19), trail, area)),
        equal_to(("observation", True, ((56, 23),))),
        "Scattered missing cells did not leave the continuous opening visible",
    )


def test_a_robot_at_the_opening_cannot_reverse_after_a_rejection() -> None:
    """A later update cannot send the robot back along the wall."""
    lookout = Lookout(Floor(partition(0), 75), 0.05, (49, 19))
    reason, points, _ = lookout.observe(((29, 30), (34, 30)), lookout.reached())
    assert_that(
        (reason, points),
        equal_to(("observation", ((49, 19),))),
        "An earlier view did not stay behind the current observation",
    )
