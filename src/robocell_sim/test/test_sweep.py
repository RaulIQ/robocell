"""Conservative clearance for the entire rotating footprint."""

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.sweep import Sweep


@pytest.mark.parametrize("value", [-1, 100])
def test_an_unknown_or_occupied_corner_blocks_a_turn(value: int) -> None:
    """The farthest padded corner touches this cell during a revolution."""
    cells = [0] * 400
    cells[214] = value
    assert_that(
        Sweep(cells, 20, 0.05)((0.49, 0.51)),
        equal_to(obj=False),
        "The swept footprint did not include its farthest corner",
    )


def test_a_distant_obstacle_cannot_prevent_a_clear_rotation() -> None:
    """An obstruction outside the swept radius leaves the turn clear."""
    cells = [0] * 400
    cells[215] = 100
    assert_that(
        Sweep(cells, 20, 0.05)((0.49, 0.51)),
        equal_to(obj=True),
        "A known clear footprint did not permit rotation",
    )
