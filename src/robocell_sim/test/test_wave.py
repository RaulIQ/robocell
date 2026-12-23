"""Connectivity of free cells between depth bands."""

from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.wave import Wave


def test_a_diagonal_contact_cannot_rejoin_two_routes() -> None:
    """Two diagonal tiles lack a shared free edge."""
    depths = {(13, 9): 7, (14, 10): 9, (14, 11): 10}
    groups = Wave(depths, 0.073).groups(set(depths))
    assert_that(
        sorted(map(len, groups)),
        equal_to([1, 2]),
        "The diagonal cells did not remain separate",
    )


def test_a_branch_extends_to_the_start_without_the_opposite_arm() -> None:
    """Each outgoing arm retains the common route from the observation."""
    depths = {(3, 5): 0, (4, 5): 1, (4, 4): 2, (4, 6): 2, (4, 7): 3}
    _, region = Wave(depths, 0.137).branch(
        frozenset({(4, 7)}), frozenset(depths) - {(4, 7)}
    )
    assert_that(
        region,
        equal_to(frozenset(depths) - {(4, 4)}),
        "The allowed region did not exclude the opposite arm",
    )
