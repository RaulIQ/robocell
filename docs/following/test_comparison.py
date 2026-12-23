"""Protect the comparison from reconstruction and bad registration."""

import math

from hamcrest import assert_that, close_to, equal_to

from docs.following.comparison import (
    bends,
    between,
    bins,
    departure,
    progress,
    register,
    turns,
)


def test_a_long_truth_gap_cannot_be_interpolated() -> None:
    assert_that(
        between({1.0: (2, 4), 1.26: (2, 3)}, 1.11),
        equal_to(()),
        "the score filled missing truth",
    )


def test_stamped_truth_is_interpolated_between_neighbours() -> None:
    assert_that(
        between({1.0: (2, 4), 1.25: (2, 3)}, 1.125),
        equal_to((2, 3.5)),
        "ground truth came from a different instant",
    )


def test_a_pose_correction_is_inverted_before_world_registration() -> None:
    assert_that(
        math.dist(
            register((1, 4), (1, 2, math.pi / 2), (1, 0, 0), (-2.1, -2.66, 0)), (-1.1, -2.66)
        ),
        close_to(0.0, 1e-10),
        "map correction or shifted origin leaked into the forecast error",
    )


def test_route_progress_accounts_for_a_bend() -> None:
    assert_that(
        progress(((0, 0), (1, 0), (1, 2)), (1.13, 1.1)),
        close_to(2.1, 1e-10),
        "stand-off skipped the bend",
    )


def test_missing_forecasts_and_a_return_on_the_boundary_are_separate() -> None:
    assert_that(
        list(bins(1_000_000_000, 1_800_000_000, [1_520_000_000, 1_550_000_000, 1_800_000_000])),
        equal_to([1_550_000_000, 0, 0]),
        "post-return reconstruction filled a missing forecast",
    )


def test_a_reconstructed_turn_cannot_count_as_a_prospective_bend() -> None:
    assert_that(
        departure((0, 0), (0, 2), [(1.2, (0.25, 0.18)), (1.3, (0, 0.23))], 1.2),
        equal_to(""),
        "an estimate made at or after the new capture counted as a forecast",
    )


def test_a_target_path_cannot_take_credit_for_the_opposite_arm() -> None:
    assert_that(
        departure((0, 0), (0, 2), [(0.8, (0.15, -0.21)), (1.1, (0.16, 0.24))], 1.2),
        equal_to(1.1),
        "a predicted turn into the wrong arm counted as correct",
    )


def test_receipt_order_cannot_reverse_truth() -> None:
    assert_that(
        between({3.125: (2, 1), 3: (0, 3)}, 3.0625),
        equal_to((1, 2)),
        "receipt order changed the frame interpolation",
    )


def test_a_straight_path_near_an_exit_is_not_a_turn() -> None:
    assert_that(
        turns((-1, 0), (0, 0), (0, 1), [(-0.2, 0.1), (0, 0.1), (0.2, 0.1)]),
        equal_to(False),
        "a point near the outgoing leg was mistaken for a turn",
    )


def test_two_segments_establish_a_bend() -> None:
    assert_that(
        turns((-1, 0), (0, 0), (0, 1), [(-0.2, 0.04), (0, 0.02), (0, 0.17)]),
        equal_to(True),
        "a genuine bend in one forecast went unrecorded",
    )


def test_a_turn_after_passage_and_before_return_is_not_prospective() -> None:
    assert_that(
        bends(
            ((-1, 0), (0, 0), (0, 1)),
            (1.13,),
            [],
            [(0.5, 2.2)],
            [],
            [(1.27, [(-0.2, 0.04), (0, 0.02), (0, 0.17)])],
        )[0],
        equal_to(
            {
                "bend": 1,
                "mapped": "",
                "path": 1.27,
                "prospective": "",
                "target": 1.13,
                "robot": "",
                "return_s": 2.2,
            }
        ),
        "a late path entered the prospective column",
    )
