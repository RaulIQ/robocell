"""Metric travel from an actual capture through a sequence of bends."""

from math import inf, nan, pi

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.forecast import Forecast
from robocell_sim.robot.implementations.following.motion import Motion
from robocell_sim.robot.implementations.following.search import Search
from robocell_sim.robot.interfaces.estimating import Estimate
from robocell_sim.robot.interfaces.searching import Point, Trail


def test_the_robot_follows_one_metre_behind_the_hidden_marker() -> None:
    """Three metres of hidden travel include a metre before the bend."""
    path = ((0.0, 0.0), (1.0, 0.0), (1.0, 3.5))
    motion = (754_231_457, (9.0, -4.5), (0.6, -0.8), True)
    assert_that(
        Forecast(path, (), 1.0, {(1.0, 1.0)}.__contains__).predict(
            motion, 3_754_231_457, (-1.0, 0.0)
        ),
        equal_to(((1.0, 2.0), ((1.0, 1.0), pi / 2), 0.0)),
        "The robot did not retain the stand-off past the bend",
    )


def test_uneven_spacing_and_duplicates_cannot_rotate_the_camera() -> None:
    """A goal exactly on a repeated vertex faces the outgoing segment."""
    path = ((-1.25, 2.0), (-1.0, 2.0), (0.0, 2.0), (0.0, 2.0), (0.0, -1.5))
    motion = (59, (-1.25, 2.0), (0.0, 0.5), True)
    assert_that(
        Forecast(path, (), 0.75, {(0.0, 2.0)}.__contains__).predict(
            motion, 4_000_000_059, (-2.0, 2.0)
        ),
        equal_to(((0.0, 1.25), ((0.0, 2.0), -pi / 2), 0.0)),
        "The camera did not face the next passage",
    )


def test_a_wall_can_separate_nearby_ends_of_a_u_turn() -> None:
    """The return leg lies close to the robot across a wall."""
    path = ((0.0, 0.0), (2.0, 0.0), (2.0, 0.75), (0.0, 0.75))
    motion = (175, (0.0, 0.0), (1.0, 0.0), True)
    assert_that(
        Forecast(path, (), 1.0, {(1.0, 0.75)}.__contains__).predict(
            motion, 4_750_000_175, (0.5, 0.0)
        ),
        equal_to(((0.0, 0.75), ((1.0, 0.75), pi), 0.0)),
        "Proximity across the wall did not preserve along-route progress",
    )


def test_the_camera_looks_along_the_trail_before_the_bend() -> None:
    """The goal can lie between two old sightings on the incoming leg."""
    path = ((2.5, 1.0), (2.5, 3.0))
    trail = ((0.0, 1.0), (2.25, 1.0), (2.5, 1.0))
    motion = (15, (2.5, 1.0), (0.5, 0.0), True)
    assert_that(
        Forecast(path, trail, 1.25, {(1.75, 1.0)}.__contains__).predict(
            motion, 1_000_000_015, (0.5, 1.0)
        ),
        equal_to(((2.5, 1.5), ((1.75, 1.0), 0.0), 0.0)),
        "The stand-off did not extend into the observed trail",
    )


@pytest.mark.parametrize(
    ("trail", "robot", "reachable"),
    [
        ((), (0.25, 0.0), {(0.75, 0.0)}),
        (((0.0, 0.0),), (1.0, 0.0), {(0.75, 0.0)}),
        (((0.0, 0.0),), (0.25, 0.0), {(0.76, 0.0)}),
    ],
    ids=("short-trail", "already-close", "disconnected"),
)
def test_a_prediction_alone_cannot_authorize_travel(
    trail: Trail, robot: Point, reachable: set[Point]
) -> None:
    """The robot can hold even when the target position is supported."""
    path = ((1.0, 0.0), (3.0, 0.0))
    motion = (113, (1.0, 0.0), (0.5, 0.0), True)
    assert_that(
        Forecast(path, trail, 0.75, reachable.__contains__).predict(
            motion, 1_000_000_113, robot
        ),
        equal_to(((1.5, 0.0), (), 0.0)),
        "The robot did not hold without a safe stand-off ahead",
    )


@pytest.mark.parametrize(
    "motion",
    [
        (),
        (211, (1.0, 0.0), (0.0, 0.0), False),
        (211, (1.0, 0.0), (1.0, 0.0), False),
        (211, (1.0, 0.0), (0.0, 0.0), True),
        (211, (1.0, 0.0), (nan, 0.0), True),
        (211, (1.0, 0.0), (inf, 0.0), True),
        (3_000_000_212, (1.0, 0.0), (0.5, 0.0), True),
    ],
)
def test_invalid_motion_cannot_advance_a_stopped_target(
    motion: Estimate,
) -> None:
    """A stopped target and a rewound clock offer no forward evidence."""
    assert_that(
        Forecast(((1.0, 0.0), (2.0, 0.0)), (), 0.5, bool).predict(
            motion, 3_000_000_211, (0.0, 0.0)
        ),
        equal_to(()),
        "The forecast did not reject weak evidence",
    )


@pytest.mark.parametrize("path", [(), ((1.0, 0.0),), ((1.0, 0.0), (1.0, 0.0))])
def test_unrepresented_travel_cannot_extend_a_zero_length_path(
    path: Trail,
) -> None:
    """No known direction remains when the validated path is empty."""
    assert_that(
        Forecast(path, (), 0.5, bool).predict(
            (23, (1.0, 0.0), (0.5, 0.0), True), 2_000_000_023, (0.0, 0.0)
        ),
        equal_to(((1.0, 0.0), (), 1.0) if path else ()),
        "An empty path did not prevent extrapolation",
    )


def test_map_extensions_represent_only_travel_since_capture() -> None:
    """A paused clock allows new map coverage without adding travel."""
    search = Search(12_322_000_000)
    for index in range(4):
        search = search.remember(57 + index * 250_000_000, (index * 0.25, 0.0))
    track = search.track()
    motion = Motion(track[0])()
    path = ((0.75, 0.0), (2.0, 0.0), (2.0, 1.0), (4.0, 1.0))
    results = [
        Forecast(path[:end], track[1], 0.5, bool).predict(
            motion, 3_750_000_057, (0.0, 0.0)
        )
        for end in (2, 3, 4, 4)
    ]
    assert_that(
        (results, search.track()),
        equal_to(
            (
                [
                    ((2.0, 0.0), ((1.5, 0.0), 0.0), 1.75),
                    ((2.0, 1.0), ((2.0, 0.5), pi / 2), 0.75),
                    ((2.75, 1.0), ((2.25, 1.0), 0.0), 0.0),
                    ((2.75, 1.0), ((2.25, 1.0), 0.0), 0.0),
                ],
                track,
            )
        ),
        "Replanning did not preserve the capture, trail and outstanding travel",
    )


def test_rounding_at_a_bend_cannot_point_the_camera_into_the_wall() -> None:
    """Subtracting decimal lengths can leave a fraction of a cell edge."""
    path = ((0.0, 0.0), (0.1, 0.0), (0.1, 1.0))
    motion = (83, (0.0, 0.0), (0.5, 0.0), True)
    prediction = Forecast(path, (), 0.2, bool).predict(
        motion, 600_000_083, (-0.63, 0.0)
    )
    assert_that(
        prediction and prediction[1] and prediction[1][1],
        equal_to(pi / 2),
        "The camera did not align with the outgoing leg",
    )


def test_a_degenerate_plan_cannot_drive_along_the_old_trail() -> None:
    """A repeated start offers no route beyond the last observation."""
    path = ((1.0, 0.0), (1.0, 0.0))
    trail = ((0.0, 0.0), (0.75, 0.0))
    assert_that(
        Forecast(path, trail, 0.5, bool).predict(
            (23, (1.0, 0.0), (0.5, 0.0), True), 2_000_000_023, (0.0, 0.0)
        ),
        equal_to(((1.0, 0.0), (), 1.0)),
        "An exhausted path did not hold the robot",
    )


@pytest.mark.parametrize(
    ("path", "robot"),
    [
        (((0.0, 0.0), (inf, 1.0)), (0.25, 0.0)),
        (((0.0, 0.0), (1.0, nan)), (0.25, 0.0)),
        (((0.0, 0.0), (1.0, 0.0)), (nan, 0.0)),
    ],
)
def test_nonfinite_map_points_cannot_support_a_prediction(
    path: Trail, robot: Point
) -> None:
    """An invalid transform invalidates the geometric calculation."""
    assert_that(
        Forecast(path, (), 0.25, bool).predict(
            (23, (0.0, 0.0), (0.5, 0.0), True), 2_000_000_023, robot
        ),
        equal_to(()),
        "The forecast did not reject nonfinite coordinates",
    )
