"""Known space along the selected target passage."""

from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.clearance import Clearance
from robocell_sim.robot.implementations.following.floor import Floor
from robocell_sim.ros.implementations.pose.grid import Grid

from test.mapping import grid


def test_a_path_cannot_graze_a_wall_between_two_free_vertices() -> None:
    """Leave a known margin on both sides of the target."""
    cells = (0,) * 10 + (100,) + (0,) * 24
    floor = Floor(cells, 7)
    clearance = Clearance(
        floor,
        Grid(grid(cells, 7)).cell,
        1.0,
        frozenset((i, 2) for i in range(7)),
    )
    assert_that(
        clearance.contains(((1.0, 2.0), (5.0, 2.0))),
        equal_to(obj=False),
        "The route did not leave clearance next to the wall",
    )


def test_a_tiny_resolution_cannot_exhaust_the_cell_budget() -> None:
    """Reject an infeasible margin before enumerating its neighborhood."""
    cells = (0,) * 25
    clearance = Clearance(
        Floor(cells, 5),
        Grid(grid(cells, 5)).cell,
        1e-36,
        frozenset({(2, 2)}),
    )
    assert_that(
        clearance.permits((2.0, 2.0)),
        equal_to(obj=False),
        "The map did not reject an unrepresentable margin",
    )
