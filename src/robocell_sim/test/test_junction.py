"""Decisions at the same junction with different observed entries."""

from itertools import combinations
from math import dist

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.junction import Junction
from robocell_sim.robot.interfaces.space import Cell


def junction(lower: int, upper: int) -> Junction:
    """Build a 75 cm eastbound corridor ending in two transverse arms."""
    cells = [100] * (65 * 83)
    for y in range(1, 82):
        cells[65 * y + 48 : 65 * y + 63] = [
            lower if y in range(1, 34) else upper
        ] * 15
    for y in range(34, 49):
        cells[65 * y + 1 : 65 * y + 63] = [0] * 62
    return Junction(cells, 65, 0.05, (22, 41))


@pytest.mark.parametrize("direction", [-1, 1])
def test_an_observed_entry_preserves_only_the_entered_arm(
    direction: int,
) -> None:
    """Two sightings in the arm resolve the choice even after map growth."""
    trail = (
        (36, 41),
        (43, 41),
        (55, 41),
        (55, 41 + direction * 11),
        (55, 41 + direction * 15),
    )
    reason, points, allowed = junction(0, 0).resolve(trail)
    assert_that(
        (
            reason,
            len(points),
            abs(points[0][0] - 55) <= 1,
            direction * (points[0][1] - 41) in range(27, 38),
            trail[-1] in allowed,
            (55, 41 - direction * 20) in allowed,
        ),
        equal_to(("passage", 1, True, True, True, False)),
        "The observed entry did not restrict the path to its own arm",
    )


@pytest.mark.parametrize(
    "tail",
    [
        ((41, 41),),
        ((51, 41), (55, 41)),
        ((52, 41), (55, 42), (54, 41)),
        ((55, 41), (55, 44)),
        ((55, 41), (55, 44), (55, 47)),
        ((55, 41), (55, 38)),
    ],
)
def test_heading_or_noise_cannot_choose_an_arm(tail: tuple[Cell, ...]) -> None:
    """Heading changes in the shared opening leave both arms plausible."""
    assert_that(
        junction(0, 0).resolve(((28, 41), (37, 41), *tail)),
        equal_to(("ambiguous", (), frozenset())),
        "The visible split did not remain unresolved",
    )


def test_a_side_opening_requires_a_clear_view_before_commitment() -> None:
    """A known route cannot eliminate an unexplored alternative."""
    reason, points, allowed = junction(-1, 0).resolve(((29, 41), (41, 41)))
    assert_that(
        (
            reason,
            bool(points),
            all(
                y in range(38, 43) and x in range(51, 60) and (x, y) in allowed
                for x, y in points
            ),
        ),
        equal_to(("frontier", True, True)),
        "The hidden arm did not receive a viewpoint on the known side",
    )


def test_a_newly_revealed_alternative_changes_the_decision() -> None:
    """Only known walls eliminate other possible exits."""
    trail = ((29, 41), (39, 41))
    assert_that(
        [junction(value, 0).resolve(trail)[0] for value in (100, -1, 0)],
        equal_to(["passage", "frontier", "ambiguous"]),
        "The current map did not change the route classification",
    )


def test_a_wall_has_no_intermediate_goal() -> None:
    """All continuations end at a known wall."""
    assert_that(
        junction(100, 100).resolve(((44, 41), (59, 41))),
        equal_to(("closed", (), frozenset())),
        "The wall did not prevent a forecast",
    )


def test_a_wide_corridor_offers_the_middle_of_its_last_cross_section() -> None:
    """The furthest BFS cell would lie near a wall."""
    _, points, _ = junction(100, 0).resolve(((32, 38), (42, 38)))
    assert_that(
        [(abs(x - 55) <= 1, y in range(70, 78)) for x, y in points],
        equal_to([(True, True)]),
        "The waypoint did not retain clearance near the middle of the arm",
    )


@pytest.mark.parametrize("vent", [-1, 0, 100])
def test_an_opening_behind_the_last_turn_cannot_reverse_the_choice(
    vent: int,
) -> None:
    """Only the part ahead changes after a branch was entered."""
    reason, points, allowed = junction(vent, 0).resolve(
        ((55, 49), (55, 51), (55, 54))
    )
    assert_that(
        (reason, (55, 25) in allowed, points[0][1] in range(69, 78)),
        equal_to(("passage", False, True)),
        "An earlier junction did not stay behind the entered arm",
    )


def test_a_single_position_in_an_arm_cannot_certify_entry() -> None:
    """A later jump cannot resolve the last reliable fork."""
    assert_that(
        junction(0, 0).resolve(((36, 41), (43, 41), (55, 41), (55, 56))),
        equal_to(("ambiguous", (), frozenset())),
        "The fork did not require two observations in the chosen arm",
    )


def test_a_terminal_frontier_preserves_the_known_part_of_a_bend() -> None:
    """The observation goal stops before unknown cells after the bend."""
    cells = [100] * (65 * 83)
    for y in range(34, 49):
        cells[65 * y + 1 : 65 * y + 63] = [0] * 62
    for y in range(49, 82):
        cells[65 * y + 48 : 65 * y + 63] = [
            0 if y in range(49, 72) else -1
        ] * 15
    reason, points, area = Junction(cells, 65, 0.05, (22, 41)).resolve(
        ((29, 41), (41, 41))
    )
    assert_that(
        (reason, (41, 41) in area, (55, 60) in area, (55, 72) in area, points),
        equal_to(("frontier", True, True, False, ((55, 67),))),
        "The route did not end on visible floor beyond the bend",
    )


def test_a_revealed_second_split_still_needs_a_choice() -> None:
    """Entering the first arm supplies no evidence for the next fork."""
    cells = [100] * (65 * 95)
    for y in range(1, 73):
        cells[65 * y + 25 : 65 * y + 40] = [0] * 15
    for y in range(34, 49):
        cells[65 * y + 1 : 65 * y + 25] = [0] * 24
    for y in range(70, 85):
        cells[65 * y + 1 : 65 * y + 64] = [0] * 63
    assert_that(
        Junction(cells, 65, 0.05, (22, 41)).resolve(
            ((32, 52), (32, 55), (32, 58))
        ),
        equal_to(("ambiguous", (), frozenset())),
        "The second split did not require a separate observation",
    )


def test_a_narrow_strip_keeps_a_safe_view_on_the_known_side() -> None:
    """The target reached a strip too narrow for the robot."""
    cells = [100] * (65 * 45)
    for y in range(13, 27):
        cells[65 * y + 10 : 65 * y + 60] = [0] * 50
    for y in range(27, 34):
        cells[65 * y + 33 : 65 * y + 55] = [0] * 22
        cells[65 * y + 55 : 65 * y + 60] = [-1] * 5
    for x in range(36, 55):
        cells[65 * 27 + x] = -1
    reason, points, area = Junction(cells, 65, 0.05, (20, 21)).resolve(
        ((34, 30), (41, 30))
    )
    assert_that(
        (reason, (41, 27) in area, points),
        equal_to(
            (
                "observation",
                False,
                (
                    (41, 22),
                    (46, 22),
                    (36, 22),
                    (40, 18),
                    (45, 18),
                    (32, 21),
                    (50, 21),
                ),
            )
        ),
        "The narrow frontier did not leave a clear view on the known side",
    )


def test_a_frontier_at_the_capture_cannot_hide_a_longer_continuation() -> None:
    """Prefer a usable continuation on the same frontier."""
    area = frozenset((x, y) for x in range(76) for y in range(72))
    edges = ((((53, 61),), area), (((62, 53),), area))
    assert_that(
        Junction([0] * (76 * 72), 76, 0.05, (24, 54)).views(
            edges, (53, 60), ((45, 60), (53, 60))
        )[1][0],
        equal_to((62, 53)),
        "The longer continuation did not precede the one-cell frontier",
    )


def test_adjacent_unknown_groups_cannot_duplicate_a_goal() -> None:
    """Two openings can share their nearest clear viewpoint."""
    area = frozenset((x, y) for x in range(9) for y in range(9))
    edges = ((((0, 3), (0, 4)), area), (((1, 8), (2, 8)), area))
    assert_that(
        Junction([0] * 81, 9, 0.05, (4, 4)).views(edges, (2, 4))[1],
        equal_to(((4, 4),)),
        "The openings did not share the only viewpoint",
    )


def test_an_unknown_strip_cannot_be_crossed_to_observe_the_target() -> None:
    """Only free floor on the robot side supports travel."""
    cells = [-1] * (48 * 37)
    for y in range(12, 27):
        cells[48 * y + 10 : 48 * y + 42] = [0] * 32
    reason, points, area = Junction(cells, 48, 0.05, (15, 20)).resolve(
        ((34, 30), (38, 30))
    )
    assert_that(
        (reason, (38, 27) in area, (15, 20) in area, points),
        equal_to(("observation", False, True, ((37, 22), (32, 22), (36, 18)))),
        "A break in the map did not keep motion on the observed side",
    )


@pytest.mark.parametrize(
    ("lower", "expected"), [(0, "ambiguous"), (-1, "frontier")]
)
def test_a_turn_inside_the_shared_zone_cannot_establish_entry(
    lower: int, expected: str
) -> None:
    """No observation crossed the mouth of either arm."""
    trail = ((51, 41), (53, 41), (55, 41), (55, 43), (55, 45), (55, 47))
    assert_that(
        junction(lower, 0).resolve(trail)[0],
        equal_to(expected),
        "The choice did not stay open inside the split",
    )


@pytest.mark.parametrize("begin", [36, 42, 46, 51])
def test_the_opposite_frontier_cannot_pull_an_observed_turn_back(
    begin: int,
) -> None:
    """A crossed mouth excludes the earlier frontier."""
    approach = tuple((x, 41) for x in range(begin, 55, 2))
    entry = tuple((55, y) for y in range(41, 56, 2))
    reason, points, area = junction(-1, 0).resolve(approach + entry)
    assert_that(
        (reason, (55, 41) in area, points[0][1] in range(68, 79)),
        equal_to(("passage", False, True)),
        "An observed turn did not exclude the earlier opening",
    )


def strip() -> list[int]:
    """Place an eastbound strip at a frontier south of the last sighting."""
    cells = [-1] * (68 * 40)
    for y in range(13, 24):
        cells[68 * y + 11 : 68 * y + 62] = [0] * 51
    return cells


def test_a_free_neighbor_inside_the_footprint_can_anchor_observation() -> None:
    """The unknown robot cell remains outside the connected floor."""
    reason, points, area = Junction(strip(), 68, 0.05, (10, 23)).resolve(
        ((29, 30), (34, 30))
    )
    assert_that(
        (reason, (34, 19) in points, (10, 23) in area, (11, 23) in area),
        equal_to(("observation", True, False, True)),
        "The viewpoint did not stay connected to known floor under the robot",
    )


@pytest.mark.parametrize(
    ("cell", "spacing", "occupancy"),
    [
        ((10, 23), 0.05, 100),
        ((-1, 23), 0.05, -1),
        ((10, 23), 0.15, -1),
        ((10, 23), 0.05, 0),
    ],
)
def test_an_invalid_origin_cannot_start_a_walk(
    cell: Cell, spacing: float, occupancy: int
) -> None:
    """An isolated second neighbor cannot choose which side is reachable."""
    cells = strip()
    if occupancy == 0:
        cells[68 * 23 + 9] = 0
    else:
        cells[68 * 23 + 10] = occupancy
    assert_that(
        Junction(cells, 68, spacing, cell).resolve(((29, 30), (34, 30))),
        equal_to(("unknown", (), frozenset())),
        "The unsupported origin did not prevent motion",
    )


def test_a_blocked_first_ray_cannot_hide_a_nearby_view() -> None:
    """A displaced camera needs a wide sightline past the obstacle."""
    cells = strip()
    cells[68 * 24 + 34] = 100
    reason, points, _ = Junction(cells, 68, 0.05, (14, 23)).resolve(
        ((29, 30), (34, 30))
    )
    assert_that(
        (reason, (34, 19) in points, (30, 19) in points or (38, 19) in points),
        equal_to(("observation", False, True)),
        "The obstructed centre did not give way to a neighboring view",
    )


def test_a_forward_frontier_can_be_seen_beside_a_wall() -> None:
    """A wall hides the capture but the visible opening admits more views."""
    cells = strip()
    cells[68 * 24 + 10 : 68 * 24 + 48] = [100] * 38
    reason, points, area = Junction(cells, 68, 0.05, (14, 23)).resolve(
        ((29, 30), (34, 30))
    )
    assert_that(
        (
            reason,
            (34, 19) in points,
            len(points) > 1,
            all(p in area for p in points),
        ),
        equal_to(("observation", True, True, True)),
        "The visible boundary did not offer alternative clear viewpoints",
    )


def test_a_closed_wall_cannot_authorize_a_blind_observation() -> None:
    """A frontier behind the robot cannot support a forward view."""
    cells = strip()
    cells[68 * 24 + 10 : 68 * 24 + 63] = [100] * 53
    cells[68 * 12 + 10 : 68 * 12 + 63] = [100] * 53
    for y in range(13, 24):
        cells[68 * y + 62] = 100
    assert_that(
        Junction(cells, 68, 0.05, (14, 23)).resolve(((29, 30), (34, 30))),
        equal_to(("unknown", (), frozenset())),
        "The wall did not prevent a blind approach",
    )


def test_float_map_resolution_cannot_reoffer_a_rejected_neighbor() -> None:
    """Four cells at 5 cm remain within the rejection radius."""
    points = Junction(strip(), 68, 0.05000000074505806, (14, 23)).resolve(
        ((29, 30), (34, 30))
    )[1]
    radius = 4
    assert_that(
        len(points) > 1
        and all(dist(a, b) > radius for a, b in combinations(points, 2)),
        equal_to(obj=True),
        "The next view did not move beyond the rejected neighborhood",
    )


def test_a_narrow_slit_remains_an_alternative_to_the_opening() -> None:
    """Prefer a wider sightline and retain the slit as another view."""
    cells = strip()
    cells[68 * 24 + 10 : 68 * 24 + 48] = [100] * 38
    cells[68 * 24 + 35] = -1
    _, points, _ = Junction(cells, 68, 0.05, (14, 23)).resolve(
        ((29, 30), (34, 30))
    )
    assert_that(
        (points[:1], (35, 19) in points),
        equal_to((((47, 19),), True)),
        "The opening did not retain the narrow direct view",
    )


def recessed(robot: Cell) -> Junction:
    """Place a pillar on the sloped section behind the entered arm."""
    cells = [100] * (79 * 82)
    for y in range(24, 46):
        cells[79 * y + 11 : 79 * y + 68] = [0] * 57
    for y in range(46, 61):
        cells[79 * y + 48 : 79 * y + 68] = [0] * 20
    cells[79 * 23 + 20 : 79 * 23 + 36] = [-1] * 16
    cells[79 * 41 + 60] = 100
    cells[79 * 61 + 60] = -1
    cells[79 * 53 + 60] = 100
    return Junction(cells, 79, 0.05, robot)


@pytest.mark.parametrize("drift", [1, 2])
def test_a_pillar_cannot_reopen_the_previous_junction(drift: int) -> None:
    """Observation still approaches the entered arm after a noisy sighting."""
    robot = (44, 40)
    trail = (*((60, y) for y in range(47, 54)), (61, 52), (60 + drift, 53))
    reason, points, area = recessed(robot).resolve(trail)
    assert_that(
        (
            reason,
            bool(points),
            all(
                p in area
                and dist(p, trail[0]) < dist(robot, trail[0])
                and dist(p, trail[-1]) < dist(robot, trail[-1])
                for p in points
            ),
        ),
        equal_to(("observation", True, True)),
        "The noisy sighting did not keep the previous junction behind",
    )


def test_a_robot_inside_the_arm_cannot_reverse_to_its_entrance() -> None:
    """No known observation position improves the current view."""
    trail = (*((60, y) for y in range(47, 54)), (61, 52), (62, 53))
    assert_that(
        recessed((62, 51)).resolve(trail),
        equal_to(("unknown", (), frozenset())),
        "The old frontier did not stay behind the robot",
    )


def test_a_return_bend_can_end_behind_the_observed_entry() -> None:
    """The forward route turns twice to reach a frontier on the left."""
    cells = [100] * (65 * 48)
    for y in range(6, 42):
        cells[65 * y + 46 : 65 * y + 59] = [0] * 13
    for y in (*range(6, 19), *range(29, 42)):
        cells[65 * y + 6 : 65 * y + 46] = [0] * 40
    for y in range(29, 42):
        cells[65 * y + 5] = -1
    reason, points, area = Junction(cells, 65, 0.05, (14, 12)).resolve(
        ((19, 12), (21, 12), (27, 12))
    )
    assert_that(
        (reason, (10, 12) in area, points),
        equal_to(("frontier", False, ((10, 35),))),
        "The bend did not preserve the frontier beyond its second turn",
    )


@pytest.mark.parametrize("trail", [(), ((65, 19),), ((65, 19), (65, 19))])
def test_an_incomplete_trail_cannot_establish_an_entrance(
    trail: tuple[Cell, ...],
) -> None:
    """The search requires two distinct observations before any approach."""
    assert_that(
        Junction([0] * (91 * 40), 91, 0.05, (69, 11)).resolve(trail),
        equal_to(("unknown", (), frozenset())),
        "The incomplete trail did not prevent an unsupported approach",
    )


def test_a_new_forward_opening_takes_priority_over_a_side_edge() -> None:
    """The same connected frontier expanded beyond the initial blind strip."""
    area = frozenset((x, y) for x in range(90) for y in range(90))
    edges = ((((62, 53),), area), (((80, 74),), area))
    assert_that(
        Junction([0] * (90 * 90), 90, 0.05, (24, 54)).views(
            edges, (53, 60), ((45, 60), (53, 60))
        )[1][0],
        equal_to((80, 74)),
        "The newly visible continuation did not extend the target route",
    )
