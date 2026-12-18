"""A reachable camera viewpoint along the lost target track."""

from hamcrest import assert_that, equal_to, greater_than_or_equal_to
from robocell_sim.robot.implementations.following.viewpoint import Vantage


def test_a_wall_cannot_be_chosen_as_a_camera_viewpoint() -> None:
    """A solid wall cuts off the observed corridor."""
    cells = [0] * 289
    for row in range(17):
        cells[row * 17 + 7] = 100
    assert_that(
        Vantage(cells, 17, 0.1).choose((2, 8), (12, 8), (13, 8)),
        equal_to(()),
        "the search did not respect the wall",
    )


def test_an_open_corridor_offers_a_viewpoint_behind_the_last_sighting() -> None:
    """A clear line of sight allows the preferred approach."""
    assert_that(
        Vantage([0] * 961, 31, 0.1).choose((4, 12), (13, 14), (19, 14)),
        equal_to(((12, 14),)),
        "the chosen viewpoint did not overlook the observed corridor",
    )


def test_an_unmapped_corridor_offers_a_connected_frontier() -> None:
    """The search can stop at the edge of mapped space."""
    cells = [-1] * 961
    for row in range(10, 15):
        cells[row * 31 + 1 : row * 31 + 8] = [0] * 7
    assert_that(
        Vantage(cells, 31, 0.1).choose((2, 12), (23, 12), (26, 12)),
        equal_to(((7, 12),)),
        "the incomplete map did not supply a reachable frontier",
    )


def test_a_marked_target_cell_cannot_hide_the_entire_corridor() -> None:
    """One blocked ray leaves other camera rays available."""
    cells = [0] * 961
    cells[14 * 31 + 19] = 100
    assert_that(
        len(Vantage(cells, 31, 0.1).choose((4, 12), (13, 14), (19, 14))),
        equal_to(1),
        "the search did not look around the marked cell",
    )


def test_a_failed_viewpoint_cannot_be_chosen_again_for_the_same_loss() -> None:
    """A retry must leave the failed camera position."""
    choices = Vantage([0] * 961, 31, 0.1, ((12, 14),)).choose(
        (4, 12), (13, 14), (19, 14)
    )
    assert_that(
        len(choices) == 1 and choices[0] != (12, 14),
        equal_to(obj=True),
        "the search did not replace the failed viewpoint",
    )


def test_a_failed_frontier_cannot_hide_other_reachable_frontiers() -> None:
    """A rejected frontier leaves other reachable choices."""
    cells = [-1] * 961
    for row in range(10, 15):
        cells[row * 31 + 1 : row * 31 + 8] = [0] * 7
    choices = Vantage(cells, 31, 0.1, ((7, 12),)).choose(
        (2, 12), (23, 12), (26, 12)
    )
    assert_that(
        len(choices), equal_to(1), "the search did not offer another frontier"
    )


def test_a_second_viewpoint_advances_along_the_observed_track() -> None:
    """The next position must look farther along the corridor."""
    choices = Vantage([0] * 961, 31, 0.1, ((12, 14),)).choose(
        (12, 14), (13, 14), (19, 14)
    )
    assert_that(
        choices[0][0],
        greater_than_or_equal_to(17),
        "the replacement viewpoint did not advance along the track",
    )


def test_a_known_sighting_cannot_hide_a_reachable_retry() -> None:
    """A known target cell may be disconnected from the robot."""
    cells = [-1] * (41 * 21)
    for row in range(6, 15):
        cells[row * 41 : row * 41 + 14] = [0] * 14
    cells[10 * 41 + 24] = 0
    choices = Vantage(cells, 41, 0.1, ((12, 10),)).choose(
        (3, 10), (18, 10), (24, 10)
    )
    assert_that(
        bool(choices),
        equal_to(obj=True),
        "the search did not find an alternative behind the target",
    )


def test_a_coincident_track_cannot_define_a_search_direction() -> None:
    """The robot and both sightings occupy the same cell."""
    assert_that(
        Vantage((0,) * 49, 7, 0.13).choose((3, 4), (3, 4), (3, 4)),
        equal_to(()),
        "The search did not reject a direction of zero length",
    )
