"""Stand on the observed side of an opening after nearby views fail."""

from itertools import combinations
from math import atan2, dist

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


def test_the_first_view_advances_toward_the_only_visible_opening() -> None:
    """A wall hides the capture from the nearest patch of free floor."""
    lookout = Lookout(Floor(partition(0), 75), 0.05, (17, 19))
    _, points, _ = lookout.observe(((29, 30), (34, 30)), lookout.reached())
    assert_that(
        points[:1],
        equal_to(((49, 19),)),
        "The robot did not advance to the known side of the opening",
    )


def test_a_grazing_ray_cannot_delay_a_reachable_opening() -> None:
    """A missing cell in the partition admits a ray from only one position."""
    cells = partition(0)
    cells[75 * 24 + 34] = -1
    floor = Floor(cells, 75)
    lookout = Lookout(floor, 0.05, (17, 19))
    _, points, _ = lookout.observe(((29, 30), (34, 30)), lookout.reached())
    assert_that(
        (points[:1], (34, 19) in points),
        equal_to((((49, 19),), True)),
        "The single ray did not stay behind the wider view in priority",
    )


@pytest.mark.parametrize("row", [30, 31])
def test_more_floor_reveals_a_view_back_around_the_partition(row: int) -> None:
    """The new frontier admits a direct ray where the old one could not."""
    cells = partition(0)
    for y, x in enumerate((50, 50, 50, 52, 54, 55, 57, 58), 24):
        cells[75 * y + x : 75 * y + 64] = [0] * (64 - x)
    floor = Floor(cells, 75)
    lookout = Lookout(floor, 0.05, (52, 19))
    trail = ((29, 30), (34, row))
    _, points, _ = lookout.observe(trail, lookout.reached())
    assert_that(
        [floor.clear(p, trail[-1]) for p in points[:1]],
        equal_to([True]),
        "The new map did not reveal the capture from the known side",
    )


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


@pytest.mark.parametrize("column", [60, 61])
def test_one_missing_cell_cannot_split_a_diagonal_frontier(column: int) -> None:
    """Two stretches of the same opening border one unseen cell."""
    cells = partition(0)
    for y, x in enumerate((50, 50, 52, 53, 55, 56, 58, 59, column, 62, 61), 24):
        cells[75 * y + x : 75 * y + 64] = [0] * (64 - x)
    cells[75 * 35 + 62] = 0
    floor = Floor(cells, 75)
    lookout = Lookout(floor, 0.05, (48, 19))
    trail = ((29, 30), (34, 30))
    assert_that(
        bool(lookout.observe(trail, lookout.reached())[1]),
        equal_to(obj=True),
        "A single gap did not preserve the view of the opening",
    )


def test_a_partly_mapped_sighting_cannot_hide_a_reachable_frontier() -> None:
    """A narrow mapped slit connects the sighting without a robot-sized view."""
    cells = partition(0)
    for y in range(24, 31):
        cells[75 * y + 26 : 75 * y + 29] = [100, 0, 100]
    for y in range(30, 34):
        cells[75 * y + 27 : 75 * y + 46] = [0] * 19
    floor = Floor(cells, 75)
    lookout = Lookout(floor, 0.05, (34, 18))
    _, points, area = lookout.observe(((29, 30), (34, 30)), lookout.reached())
    assert_that(
        ((34, 30) in area, points[:1]),
        equal_to((True, ((49, 19),))),
        "The thin mapped strip did not preserve the view of the opening",
    )


def test_a_known_cell_between_boundary_segments_keeps_the_opening() -> None:
    """A single obstacle leaves known floor connecting the boundary."""
    cells = partition(0)
    for y in range(24, 30):
        cells[75 * y + 41 : 75 * y + 64] = [-1] * 23
    cells[75 * 24 + 60] = 100
    lookout = Lookout(Floor(cells, 75), 0.05, (17, 19))
    assert_that(
        bool(lookout.observe(((29, 30), (34, 30)), lookout.reached())[1]),
        equal_to(obj=True),
        "The free cell did not connect the two stretches of the boundary",
    )


def test_separated_openings_can_be_observed_from_the_shared_side() -> None:
    """Keep the branch unresolved and look at both openings from safe floor."""
    cells = partition(0)
    start, opening = 33, 43
    cells[75 * 24 + opening : 75 * 24 + opening + 3] = [-1] * 3
    lookout = Lookout(Floor(cells, 75), 0.05, (start, 19))
    trail = ((29, 30), (34, 30))
    reason, points, area = lookout.observe(trail, lookout.reached())
    assert_that(
        (
            reason,
            bool(points),
            all(start <= p[0] < opening and p in area for p in points),
            tuple(lookout.focus(p, trail, area, shared=True) for p in points),
        ),
        equal_to(("shared", True, True, (((54, 26),), ((54, 26),)))),
        "The common view did not stay before both openings",
    )


def test_a_near_frontier_can_reveal_the_capture_before_the_forward_one() -> (
    None
):
    """The robot has already passed the last common viewpoint."""
    cells = [-1] * (68 * 40)
    for y in range(13, 24):
        cells[68 * y + 11 : 68 * y + 62] = [0] * 51
    cells[68 * 24 + 11 : 68 * 24 + 26] = [100] * 15
    cells[68 * 24 + 30 : 68 * 24 + 33] = [100] * 3
    floor = Floor(cells, 68)
    lookout = Lookout(floor, 0.05, (22, 18))
    trail = ((24, 30), (34, 30))
    reason, points, area = lookout.observe(trail, lookout.reached())
    assert_that(
        (reason, points[:1], lookout.focus(points[0], trail, area)),
        equal_to(("observation", ((25, 19),), ((34, 30),))),
        "The robot did not face the hidden capture through the near opening",
    )


def test_a_wall_prevents_a_common_view_of_separate_openings() -> None:
    """A detour links the regions while the wall obstructs the camera."""
    cells = partition(0)
    cells[75 * 24 + 43 : 75 * 24 + 46] = [-1] * 3
    for y in range(16, 24):
        cells[75 * y + 47] = 100
    lookout = Lookout(Floor(cells, 75), 0.05, (33, 19))
    assert_that(
        lookout.observe(((29, 30), (34, 30)), lookout.reached())[1],
        equal_to(()),
        "A known wall did not prevent the shared observation",
    )


def test_separated_openings_cannot_pull_the_robot_back_into_a_choice() -> None:
    """Once a boundary is behind the robot, no shared approach remains."""
    cells = partition(0)
    cells[75 * 24 + 43 : 75 * 24 + 46] = [-1] * 3
    lookout = Lookout(Floor(cells, 75), 0.05, (46, 19))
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


def test_a_robot_past_the_first_edge_can_observe_the_next_section() -> None:
    """The diagonal frontier extends past its first known cell."""
    floor = Floor(partition(0), 75)
    robot = (52, 19)
    lookout = Lookout(floor, 0.05, robot)
    trail = ((29, 30), (34, 30))
    _, points, reached = lookout.observe(trail, lookout.reached())
    assert_that(
        [
            (
                robot[0] <= p[0],
                bool(lookout.focus(p, trail, reached)),
                p in reached,
            )
            for p in points[:1]
        ],
        equal_to([(True, True, True)]),
        "The first edge did not leave a reachable view of the next section",
    )


@pytest.mark.parametrize("occupancy", [-1, 100])
@pytest.mark.parametrize("row", [17, 41])
def test_a_distant_capture_requires_a_reachable_view_on_its_near_side(
    occupancy: int,
    row: int,
) -> None:
    """The last capture lies beyond the radius of every safe viewpoint."""
    cells = [-1] * (75 * 65)
    for y in range(10, 25):
        cells[75 * y + 10 : 75 * y + 40] = [0] * 30
    for y in range(25, 60):
        cells[75 * y + 38 : 75 * y + 40] = [0] * 2
    cells[45::75] = [occupancy] * 65
    floor = Floor(cells, 75)
    robot = (15, 17)
    lookout = Lookout(floor, 0.05, robot)
    reason, points, area = lookout.observe(
        ((55, row), (60, row)), lookout.reached()
    )
    assert_that(
        (
            reason,
            tuple(
                (
                    robot[0] < p[0],
                    floor.clear(robot, p, known=True),
                    p in area,
                )
                for p in points[:1]
            ),
        ),
        equal_to(
            ("observation", ((True, True, True),))
            if occupancy == -1
            else ("unknown", ())
        ),
        "The distant capture did not respect the reachable near frontier",
    )


def bend() -> list[int]:
    """Place a sightline through a slit and an obstacle beside the approach."""
    cells = [100] * (91 * 64)
    for y in range(15, 30):
        cells[91 * y + 12 : 91 * y + 65] = [0] * 53
    cells[91 * 30 + 54 : 91 * 30 + 62] = [0] * 8
    for y in range(31, 53):
        cells[91 * y + 49 : 91 * y + 81] = [0] * 32
    cells[91 * 27 + 35] = 100
    return cells


@pytest.mark.parametrize("bottom", [15, 22])
def test_a_distant_view_cannot_extend_the_approach_past_a_bend(
    bottom: int,
) -> None:
    """A clear camera ray through a slit cannot extend the approach."""
    cells = bend()
    for y in range(15, bottom):
        cells[91 * y + 43] = 100
    floor = Floor(cells, 91)
    lookout = Lookout(floor, 0.05, (27, 24))
    result = lookout.observe(
        ((65, 46), (73, 47)), lookout.reached(), approach=True
    )
    assert_that(
        (
            all(
                floor.clear(p, (73, 47), known=True)
                for p in ((58, 25), (53, 25))
            ),
            result,
        ),
        equal_to((True, ("unknown", (), frozenset()))),
        "The distant views did not stay outside the local approach",
    )


@pytest.mark.parametrize(
    ("occupancy", "expected"), [(-1, ()), (0, ((48, 23),)), (100, ())]
)
def test_a_nearby_view_requires_a_known_robot_start(
    occupancy: int, expected: tuple[tuple[int, int], ...]
) -> None:
    """The robot needs known free space beside the pillar."""
    cells = bend()
    cells[91 * 24 + 27] = occupancy
    lookout = Lookout(Floor(cells, 91), 0.05, (27, 24))
    _, points, _ = lookout.observe(
        ((52, 23), (60, 23)), lookout.reached(), approach=True
    )
    assert_that(
        points,
        equal_to(expected),
        "The approach did not respect the occupancy under the robot",
    )


def test_the_approach_cannot_enter_the_observed_arm() -> None:
    """The entire square footprint stays before the first capture."""
    lookout = Lookout(Floor([0] * (91 * 40), 91), 0.05, (27, 19))
    reason, points, area = lookout.observe(
        ((65, 19), (73, 19)), lookout.reached(), approach=True
    )
    first = 65
    radius = 4
    horizon = 13
    assert_that(
        (
            reason,
            len(points),
            all(
                (x, y) in area
                and x + radius <= first
                and dist((x, y), (73, 19)) <= horizon
                for x, y in points
            ),
            all(dist(p, q) > radius for p, q in combinations(points, 2)),
        ),
        equal_to(("observation", 3, True, True)),
        "The approach did not keep three separate views before the arm",
    )


def test_a_robot_past_the_approach_cannot_return_to_the_entrance() -> None:
    """Lateral displacement cannot justify reversing through the entrance."""
    lookout = Lookout(Floor([0] * (91 * 40), 91), 0.05, (69, 11))
    assert_that(
        lookout.observe(((65, 19), (73, 19)), lookout.reached(), approach=True),
        equal_to(("unknown", (), frozenset())),
        "The earlier approach did not stay behind the robot",
    )


def test_a_known_approach_cannot_be_hidden_by_the_capture_radius() -> None:
    """A clear near-side view can lie just outside the last capture's radius."""
    cells = [100] * (68 * 40)
    for y in range(13, 22):
        cells[68 * y + 10 : 68 * y + 60] = [0] * 50
    for y in range(22, 27):
        cells[68 * y + 30 : 68 * y + 60] = [0] * 30
    floor = Floor(cells, 68)
    lookout = Lookout(floor, 0.05, (13, 17))
    reason, points, _ = lookout.observe(
        ((33, 23), (41, 23)), lookout.reached(), approach=True
    )
    assert_that(
        (reason, points[:1]),
        equal_to(("observation", ((29, 17),))),
        "The capture radius did not retain the known view before the entrance",
    )


@pytest.mark.parametrize("column", [40, 69])
def test_neither_approach_ray_can_cross_an_unknown_cell(column: int) -> None:
    """A detour leaves reachable views but breaks a required sightline."""
    cells = [0] * (91 * 88)
    for y in range(6, 82):
        cells[91 * y + column] = -1
    lookout = Lookout(Floor(cells, 91), 0.05, (27, 44))
    area = lookout.reached()
    assert_that(
        (
            (61, 44) in area,
            lookout.observe(((65, 44), (73, 44)), area, approach=True),
        ),
        equal_to((True, ("unknown", (), frozenset()))),
        "The unseen strip did not prevent an unsupported observation",
    )
