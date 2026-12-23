"""Passages beyond a target last seen travelling east."""

from dataclasses import dataclass
from typing import final

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.passages import Passages
from robocell_sim.robot.interfaces.passages import Survey
from robocell_sim.ros.implementations.pose.grid import Grid
from robocell_sim.ros.messages import OccupancyGrid


@final
@dataclass(frozen=True)
class _Layout:
    """Expand each tile to sixty centimetres on a translated map."""

    _rows: tuple[str, ...]

    def __call__(self, scale: int, origin: float) -> Survey:
        grid = OccupancyGrid()
        grid.info.width = len(self._rows[0]) * scale
        grid.info.height = len(self._rows) * scale
        grid.info.resolution = 0.6 / scale
        grid.info.origin.position.x = origin
        grid.info.origin.position.y = -origin
        grid.data = [
            {"#": 100, "?": -1}.get(tile, 0)
            for row in self._rows
            for _ in range(scale)
            for tile in row
            for _ in range(scale)
        ]
        index = "".join(self._rows).index("S")
        y, x = divmod(index, len(self._rows[0]))
        start = Grid(grid).cell(
            (origin + 0.6 * x + 0.3, 0.6 * y + 0.3 - origin)
        )
        return Passages(
            grid.data, grid.info.width, grid.info.resolution
        ).survey(start, ((start[0] - scale, start[1]), start))


@pytest.mark.parametrize(("scale", "origin"), [(6, -2.732), (12, 4.197)])
@pytest.mark.parametrize(
    ("rows", "end"),
    [
        (("#######", "#.S...#", "#######"), (5, 1)),
        (("#####", "#.S.#", "###.#", "###.#", "#####"), (3, 3)),
        (("#####", "###.#", "###.#", "#.S.#", "#####"), (3, 1)),
        (("######", "#.S..#", "####.#", "#....#", "######"), (1, 3)),
    ],
    ids=("straight", "left", "right", "return"),
)
def test_a_passage_can_turn_behind_the_last_sighting(
    rows: tuple[str, ...], end: tuple[int, int], scale: int, origin: float
) -> None:
    """Representatives remain in the final free tile through a U-turn."""
    ((tips, _),), _, _, _ = _Layout(rows)(scale, origin)
    assert_that(
        {(x // scale, y // scale) for x, y in tips},
        equal_to({end}),
        "The known passage did not reach its final tile",
    )


@pytest.mark.parametrize("scale", [6, 12])
def test_a_junction_has_two_disjoint_ends_and_one_common_entrance(
    scale: int,
) -> None:
    """Both allowed areas reach the start without visiting the other arm."""
    rows = ("#####", "###.#", "###.#", "#.S.#", "###.#", "###.#", "#####")
    (left, right), _, _, _ = _Layout(rows)(scale, -3.72)
    assert_that(
        (
            {y // scale for tips, _ in (left, right) for _, y in tips},
            {(x // scale, y // scale) for x, y in left[1] & right[1]},
        ),
        equal_to(({1, 5}, {(2, 3), (3, 3)})),
        "The two arms did not share only the approach to the fork",
    )


@pytest.mark.parametrize("length", [1, 2])
def test_a_pillar_cannot_create_a_fork_when_both_routes_rejoin(
    length: int,
) -> None:
    """Either side reaches the same exit."""
    wall = "#" * length
    gap = "." * length
    rows = (
        f"########{wall}",
        f"###.{gap}.###",
        f"#.S.{wall}...#",
        f"###.{gap}.###",
        f"########{wall}",
    )
    arms, _, _, _ = _Layout(rows)(8, 1.83)
    assert_that(len(arms), equal_to(1), "The two paths did not rejoin")


def test_a_shallow_recess_cannot_support_a_second_route() -> None:
    """The alcove ends before a second passage can persist."""
    rows = ("########", "####.###", "#.S....#", "########")
    arms, _, _, _ = _Layout(rows)(10, -1.754)
    assert_that(len(arms), equal_to(1), "The walk did not reject the recess")


def test_a_known_wall_can_confirm_a_closed_end() -> None:
    """The local entrance cannot count as a way out."""
    assert_that(
        _Layout(("####", "#.S#", "####"))(8, 2.891)[:3],
        equal_to(((), (), "closed")),
        "The wall did not close the corridor",
    )


@pytest.mark.parametrize("row", ["###?#", "###.#"])
def test_a_partial_junction_keeps_one_unknown_exit(row: str) -> None:
    """An opening outside the map and an unexplored arm both need evidence."""
    rows = (row, "#.S.#", "###.#", "###.#", "#####")
    arms, edges, reason, _ = _Layout(rows)(8, -9.83)
    assert_that(
        (len(arms), len(edges), reason),
        equal_to((1, 1, "frontier")),
        "An unknown side opening did not remain unresolved",
    )


@pytest.mark.parametrize(
    ("occupancy", "reason"), [(65, "blocked"), (-1, "unknown")]
)
def test_an_invalid_start_cannot_leak_into_free_neighbors(
    occupancy: int, reason: str
) -> None:
    """A search requires a valid starting cell."""
    assert_that(
        Passages((occupancy, 0, 0), 3, 0.37).survey((0, 0), ()),
        equal_to(((), (), reason, 0)),
        "The walk did not stop at an invalid start",
    )


def test_a_fine_grid_cannot_exhaust_the_search_budget() -> None:
    """A large open grid hits the cell cap without asserting a route."""
    cells = [0] * 601**2
    result = Passages(cells, 601, 0.005).survey((300, 300), ((250, 300),))
    assert_that(
        result,
        equal_to(((), (), "limit", 12000)),
        "The walk did not stop at its cell budget",
    )


def test_a_walk_cannot_change_the_map() -> None:
    """The incoming passage stays free for subsequent navigation."""
    cells = [0] * 43**2
    Passages(cells, 43, 0.071).survey((22, 21), ((17, 21),))
    assert_that(
        set(cells), equal_to({0}), "The original occupancy grid did not survive"
    )


def test_a_long_narrow_slit_cannot_admit_the_target() -> None:
    """A single column of known free space lacks passage width."""
    cells = [100] * 43**2
    for row in range(24, 31):
        cells[43 * row + 2 : 43 * row + 40] = [0] * 38
    for row in range(2, 24):
        cells[43 * row + 21] = 0
    arms, _, _, _ = Passages(cells, 43, 0.1).survey((9, 27), ((5, 27),))
    assert_that(len(arms), equal_to(1), "The slit did not fail the width check")


def test_a_wall_beside_the_start_cannot_hide_a_wide_passage() -> None:
    """A free sighting near one wall still connects to the central area."""
    cells = [100] * 43**2
    for row in range(24, 35):
        cells[43 * row + 2 : 43 * row + 40] = [0] * 38
    arms, _, _, _ = Passages(cells, 43, 0.05).survey((9, 24), ((5, 24),))
    assert_that(
        [(9, 24) in area for _, area in arms],
        equal_to([True]),
        "The free start did not connect to the wide passage",
    )


def test_a_narrow_unseen_end_cannot_confirm_a_wall() -> None:
    """A short visible section ends at incomplete map coverage."""
    cells = [100] * 23**2
    for row in range(4, 17):
        cells[23 * row + 2 : 23 * row + 14] = [0] * 12
    cells[23 * 11 + 14] = -1
    assert_that(
        Passages(cells, 23, 0.05).survey((10, 11), ((6, 11),))[2],
        equal_to("unknown"),
        "The narrow frontier did not preserve incomplete coverage",
    )


@pytest.mark.parametrize(
    ("row", "end", "expected"),
    [(5, 102, ("passage", 1)), (5, 60, ("closed", 0)), (16, 60, ("closed", 0))],
)
def test_the_width_of_a_corridor_cannot_be_a_second_route(
    row: int, end: int, expected: tuple[str, int]
) -> None:
    """Moving off centre cannot open a return through the entrance."""
    cells = [100] * (110 * 32)
    for y in range(1, 31):
        cells[110 * y + 2 : 110 * y + end + 1] = [0] * (end - 1)
    arms, _, reason, _ = Passages(cells, 110, 0.05).survey(
        (55, row), ((50, row),)
    )
    assert_that(
        (reason, len(arms)),
        equal_to(expected),
        "The entrance did not exclude the whole source passage",
    )


@pytest.mark.parametrize("slope", [-1, 0, 1])
def test_the_entrance_cannot_close_a_junction_at_the_last_sighting(
    slope: int,
) -> None:
    """The target reached the split without entering either arm."""
    cells = [100] * (65 * 83)
    for y in range(1, 82):
        cells[65 * y + 48 : 65 * y + 63] = [0] * 15
    for y in range(34, 49):
        cells[65 * y + 1 : 65 * y + 48] = [0] * 47
    arms, _, _, _ = Passages(cells, 65, 0.05).survey(
        (55, 41), ((41, 41 - slope), (49, 41 - slope))
    )
    assert_that(
        len(arms),
        equal_to(2),
        "The visible split did not retain both arms",
    )


@pytest.mark.parametrize(
    "positions",
    [
        ((60, 41),),
        ((60, 41), (60, 40)),
        ((60, 41), (62, 48)),
        ((60, 41), (58, 40)),
        ((50, 44),),
        ((51, 44),),
        ((52, 44),),
        ((66, 39),),
    ],
)
def test_an_isolated_obstacle_cannot_end_the_entrance_section(
    positions: tuple[tuple[int, int], ...],
) -> None:
    """The known floor around the obstacle leads back to an old frontier."""
    cells = [100] * (79 * 82)
    for y in range(24, 46):
        cells[79 * y + 11 : 79 * y + 68] = [0] * 57
    for y in range(46, 61):
        cells[79 * y + 48 : 79 * y + 68] = [0] * 20
    cells[79 * 23 + 20 : 79 * 23 + 36] = [-1] * 16
    for x, y in positions:
        cells[79 * y + x] = 100
    cells[79 * 61 + 60] = -1
    _, edges, reason, visited = Passages(cells, 79, 0.05).survey(
        (62, 53), ((60, 47),)
    )
    assert_that(
        (len(edges), reason, visited > 0),
        equal_to((0, "unknown", True)),
        "The opening behind the entrance did not stay excluded",
    )


def test_both_entrance_attempts_share_the_visit_budget() -> None:
    """The second walk alone needs 11529 visits on a five-centimetre grid."""
    cells = [0] * (190 * 122)
    cells[190 * 63 + 28] = 100
    assert_that(
        Passages(cells, 190, 0.05).survey((40, 61), ((31, 61),)),
        equal_to(((), (), "limit", 12000)),
        "The second attempt did not retain the cost of the first walk",
    )
