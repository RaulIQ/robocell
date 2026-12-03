"""Tests for choosing a reachable camera viewpoint along the lost target's track."""

from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.viewpoint import viewpoint


def test_a_wall_cannot_be_chosen_as_a_camera_viewpoint() -> None:
    cells = [0] * 289
    for row in range(17):
        cells[row * 17 + 7] = 100
    assert_that(
        viewpoint(cells, 17, 0.1, (2, 8), (12, 8), (13, 8)),
        equal_to(()),
        "the search selected a viewpoint through an impassable wall",
    )


def test_an_open_corridor_offers_a_viewpoint_behind_the_last_sighting() -> None:
    assert_that(
        viewpoint([0] * 961, 31, 0.1, (4, 12), (13, 14), (19, 14)),
        equal_to(((12, 14),)),
        "the chosen viewpoint did not overlook the observed corridor",
    )


def test_an_unmapped_corridor_offers_a_connected_frontier() -> None:
    cells = [-1] * 961
    for row in range(10, 15):
        cells[row * 31 + 1:row * 31 + 8] = [0] * 7
    assert_that(
        viewpoint(cells, 31, 0.1, (2, 12), (23, 12), (26, 12)),
        equal_to(((7, 12),)),
        "the incomplete map did not supply a reachable frontier",
    )


def test_a_marked_target_cell_cannot_hide_the_entire_corridor() -> None:
    cells = [0] * 961
    cells[14 * 31 + 19] = 100
    assert_that(
        len(viewpoint(cells, 31, 0.1, (4, 12), (13, 14), (19, 14))),
        equal_to(1),
        "one blocked sightline prevented observation of the surrounding corridor",
    )


def test_a_failed_viewpoint_cannot_be_chosen_again_for_the_same_loss() -> None:
    choices = viewpoint([0] * 961, 31, 0.1, (4, 12), (13, 14), (19, 14), ((12, 14),))
    assert_that(
        len(choices) == 1 and choices[0] != (12, 14),
        equal_to(True),
        "the failed camera position was offered again or no alternative was selected",
    )


def test_a_failed_frontier_cannot_hide_other_reachable_frontiers() -> None:
    cells = [-1] * 961
    for row in range(10, 15):
        cells[row * 31 + 1:row * 31 + 8] = [0] * 7
    choices = viewpoint(cells, 31, 0.1, (2, 12), (23, 12), (26, 12), ((7, 12),))
    assert_that(len(choices), equal_to(1), "the search overlooked every remaining frontier")


def test_a_second_viewpoint_advances_along_the_observed_track() -> None:
    choices = viewpoint([0] * 961, 31, 0.1, (12, 14), (13, 14), (19, 14), ((12, 14),))
    assert_that(bool(choices) and choices[0][0] >= 17, equal_to(True),
                "the replacement viewpoint stayed behind the last sighting")


def test_a_known_last_sighting_cannot_hide_a_reachable_retry_behind_it() -> None:
    cells = [-1] * (41 * 21)
    for row in range(6, 15):
        cells[row * 41:row * 41 + 14] = [0] * 14
    cells[10 * 41 + 24] = 0
    choices = viewpoint(cells, 41, 0.1, (3, 10), (18, 10), (24, 10), ((12, 10),))
    assert_that(bool(choices), equal_to(True),
                "the blocked route hid every alternative on the reachable side")
