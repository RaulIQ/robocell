"""Tests for motion and sight lines on a flat occupancy grid."""

from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.floor import Floor


def test_a_search_can_leave_an_unknown_start_without_offering_it() -> None:
    """Only free destinations are returned with their walking distances."""
    assert_that(
        tuple(Floor((-1, 0, 64, 65), 4).reachable((0, 0))),
        equal_to((((1, 0), 1), ((2, 0), 2))),
        "The search did not stop at the occupied threshold",
    )


def test_adjacent_rows_cannot_connect_across_a_seam() -> None:
    """A right edge cannot wrap around to the next row."""
    assert_that(
        tuple(Floor((99, 0, 0, 99), 2).reachable((1, 0))),
        equal_to((((1, 0), 0),)),
        "The search did not respect the end of the row",
    )


def test_the_walk_includes_the_last_permitted_step() -> None:
    """A search at its travel limit cannot expand into the next cell."""
    assert_that(
        tuple(Floor((0, 0, 0, 0), 4).reachable((0, 0), 2)),
        equal_to((((0, 0), 0), ((1, 0), 1), ((2, 0), 2))),
        "The walk did not respect its step limit",
    )


def test_unknown_space_beyond_the_map_cannot_occlude_a_sighting() -> None:
    """Only known obstructions stop a camera ray."""
    assert_that(
        Floor((0, -1, 64), 3).clear((0, 0), (4, 0)),
        equal_to(obj=True),
        "The camera did not see through unknown cells",
    )


def test_a_partial_last_row_cannot_extend_the_map() -> None:
    """The search and camera use the same complete rows."""
    assert_that(
        tuple(Floor((0, 0, 0, 0, 0), 3).reachable((0, 0))),
        equal_to((((0, 0), 0), ((1, 0), 1), ((2, 0), 2))),
        "The search did not stay within the complete rows",
    )


def test_a_barrier_stops_the_walk_at_the_observed_entrance() -> None:
    """The local cross-section blocks only the specified cells."""
    assert_that(
        tuple(Floor((0, 0, 0, 0), 4, frozenset({1})).reachable((2, 0))),
        equal_to((((2, 0), 0), ((3, 0), 1))),
        "The walk did not respect the blocked entrance",
    )


def test_a_known_ray_cannot_cross_an_unobserved_gap() -> None:
    """Looking along an opening requires evidence up to the boundary."""
    assert_that(
        Floor((0, -1, 0), 3).clear((0, 0), (2, 0), known=True),
        equal_to(obj=False),
        "The ray did not stop at the edge of observed space",
    )
