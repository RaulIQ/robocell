"""Velocity at the last actual marker capture."""

from math import cos, inf, nan, sin
from typing import TYPE_CHECKING

import pytest
from hamcrest import assert_that, close_to, contains_exactly, equal_to
from robocell_sim.robot.implementations.following.motion import Motion
from robocell_sim.robot.implementations.following.search import Search
from robocell_sim.robot.implementations.following.search_session import Session
from robocell_sim.robot.interfaces.searching import History
from robocell_sim.ros.implementations.pose.planar import Planar
from robocell_sim.ros.messages import Transform

if TYPE_CHECKING:
    from collections.abc import Sequence

    from hamcrest.core.matcher import Matcher


@pytest.mark.parametrize("offsets", [(0, 170, 340), (0, 83, 211, 413)])
def test_velocity_uses_rgb_capture_intervals(offsets: tuple[int, ...]) -> None:
    """A fixed velocity survives irregular sampling and delayed frames."""
    search = Search(2_319_000_000)
    for offset in offsets:
        stamp = 1_734_001_179 + offset * 1_000_000
        point = 1.37 + offset * 0.0004, -0.56 - offset * 0.0003
        search = search.remember(stamp, point)
    late = search.remember(stamp, (9.4, 3.1)).remember(stamp - 1, (4.1, 5.2))
    history, _, _ = late.track()
    velocity: Matcher[Sequence[float]] = contains_exactly(
        close_to(0.4, 1e-9), close_to(-0.3, 1e-9)
    )
    assert_that(
        Motion(history)(),
        contains_exactly(
            stamp,
            point,
            velocity,
            equal_to(obj=True),
        ),
        "The estimate did not retain the last real capture and odom velocity",
    )


@pytest.mark.parametrize("speed", [0.41, -0.37])
def test_velocity_follows_the_recent_turn(speed: float) -> None:
    """A turn after an eastbound approach changes both components."""
    history = (
        (320_000_000, (0.25, 0.0)),
        (700_000_000, (0.45, 0.0)),
        (890_000_000, (0.45, 0.19 * speed)),
        (1_120_000_000, (0.45, 0.42 * speed)),
    )
    velocity: Matcher[Sequence[float]] = contains_exactly(
        close_to(0.0, 1e-9), close_to(speed, 1e-9)
    )
    assert_that(
        Motion(history)(),
        contains_exactly(
            *history[-1],
            velocity,
            equal_to(obj=True),
        ),
        "The velocity did not follow the observed arm",
    )


@pytest.mark.parametrize(
    "history",
    [
        ((513, (1.01, 0.12)),),
        ((0, (0.32, 0.0)), (470_000_000, (0.68, 0.0))),
        ((0, (0.41, 0.0)), (0, (0.57, 0.0)), (300_000_000, (0.72, 0.0))),
        ((61, (0.41, 0.0)), (45, (0.57, 0.0)), (300_000_000, (0.72, 0.0))),
        ((0, (0.0, 0.0)), (1, (0.2, 0.0)), (2, (0.3, 0.0))),
        ((0, (0.0, 0.0)), (250_000_000, (0.0, 0.0)), (500_000_000, (0.8, 0.0))),
        (
            (0, (1.0, 0.1)),
            (340_000_000, (1.02, 0.09)),
            (710_000_000, (0.98, 0.13)),
        ),
    ],
)
def test_weak_evidence_preserves_the_pose_without_motion(
    history: History,
) -> None:
    """Jitter, jumps and insufficient time evidence cannot support travel."""
    assert_that(
        Motion(history)(),
        equal_to((*history[-1], (0.0, 0.0), False)),
        "Weak evidence did not keep the target stationary",
    )


@pytest.mark.parametrize(
    ("gap", "valid"), [(500_000_000, True), (500_000_001, False)]
)
def test_reacquisition_cannot_reuse_pre_loss_motion(
    gap: int, *, valid: bool
) -> None:
    """Only a gap beyond the freshness window splits the observations."""
    history = (
        (0, (0.0, 0.0)),
        (370_000_000, (0.074, 0.0)),
        (370_000_000 + gap, (0.174, 0.0)),
    )
    velocity: Matcher[Sequence[float]] = contains_exactly(
        close_to(0.2 if valid else 0.0, 1e-9), 0.0
    )
    assert_that(
        Motion(history)(),
        contains_exactly(*history[-1], velocity, valid),
        "The motion estimate did not respect the loss boundary",
    )


@pytest.mark.parametrize("value", [nan, inf, -inf])
def test_invalid_coordinates_cannot_replace_the_capture(value: float) -> None:
    """A bad reading cannot refresh an older prediction."""
    history = (
        (41, (0.11, 0.02)),
        (150_000_041, (0.21, 0.02)),
        (300_000_041, (0.31, 0.02)),
        (450_000_041, (value, 0.02)),
    )
    assert_that(
        Motion(history)(),
        equal_to((*history[-2], (0.0, 0.0), False)),
        "Invalid coordinates did not cancel the old velocity",
    )


def test_a_paused_clock_cannot_add_motion_or_refresh_the_trail() -> None:
    """Repeated planning during one loss leaves every observation intact."""
    search = Search(2_831_000_000)
    for index in range(5):
        search = search.remember(index * 210_000_000, (index * 0.15, 0.23))
    track = search.track()
    paused, _ = search.advance(1_522_000_000, mapped=True)
    again, _ = paused.advance(1_522_000_000, mapped=True)
    assert_that(
        (Motion(again.track()[0])(), again.track()),
        equal_to((Motion(track[0])(), track)),
        "A pause did not preserve the forecast and original track",
    )


def test_a_stationary_marker_stays_fixed_as_the_camera_turns() -> None:
    """Rotation changes camera coordinates but leaves odometry unaffected."""
    search = Search(1_826_000_000)
    for index, yaw in enumerate((-0.31, -0.07, 0.26)):
        transform = Transform()
        transform.rotation.z = sin(yaw / 2)
        transform.rotation.w = cos(yaw / 2)
        camera = (1.42 * cos(yaw), -1.42 * sin(yaw))
        search = search.remember(
            index * 231_000_000, Planar(transform).forward(camera)
        )
    history, _, _ = search.track()
    assert_that(
        Motion(history)(),
        equal_to((*history[-1], (0.0, 0.0), False)),
        "Camera rotation did not leave the marker stationary",
    )


def test_a_new_follow_request_cannot_inherit_a_velocity() -> None:
    """A cached last pose alone survives a new operator request."""
    session = Session(Search(2_458_000_000)).enable(b"first", 71)
    for index in range(4):
        session = session.remember(
            71 + index * 190_000_000, (0.12 * index, 0.47)
        )
    clean = Session(Search(2_458_000_000)).remember(570_000_071, (0.36, 0.47))
    assert_that(
        session.enable(b"second", 570_000_071),
        equal_to(clean.enable(b"second", 570_000_071)),
        "A replacement request did not discard prior motion evidence",
    )


def test_absent_observations_cannot_produce_a_prediction() -> None:
    """A stopped session has no capture to extrapolate."""
    stopped = Search(1_536_000_000).remember(87, (0.13, 0.56)).stop()
    assert_that(
        Motion(stopped.track()[0])(),
        equal_to(()),
        "The estimate did not clear on stop",
    )


def test_a_shift_followed_by_consistent_travel_preserves_velocity() -> None:
    """A brief displacement of the observed point keeps the new anchor."""
    history = (
        *((i * 95_000_000, (i * 0.0285, 0.37)) for i in range(9)),
        (860_000_000, (0.201, 0.43)),
        (952_000_000, (0.243, 0.444)),
    )
    velocity = contains_exactly(close_to(0.3, 1e-9), 0.0)
    assert_that(
        Motion(history)(),
        contains_exactly(*history[-1], velocity, equal_to(obj=True)),
        "The shift did not preserve the confirmed velocity and last capture",
    )


@pytest.mark.parametrize(
    "tail",
    [
        (),
        ((952_000_000, (0.201, 0.43)),),
        ((952_000_000, (0.203, 0.432)),),
        ((952_000_000, (0.201, 0.462)),),
        ((952_000_000, (0.158, 0.43)),),
        ((952_000_000, (0.2856, 0.37)),),
        ((952_000_000, (0.243, 0.444)), (992_000_000, (0.277, 0.391))),
        ((952_000_000, (0.243, 0.444)), (992_000_000, (0.243, 0.444))),
    ],
)
def test_a_shift_requires_continued_travel_along_the_previous_leg(
    tail: History,
) -> None:
    """Stops, turns, reversals and multiple jumps contradict the old fit."""
    history = (
        *((i * 95_000_000, (i * 0.0285, 0.37)) for i in range(9)),
        (860_000_000, (0.201, 0.43)),
        *tail,
    )
    assert_that(
        Motion(history)(),
        equal_to((*history[-1], (0.0, 0.0), False)),
        "A contradictory capture did not retire the previous velocity",
    )


def test_a_shift_cannot_start_motion_from_stationary_jitter() -> None:
    """The same last two sightings require independent earlier motion."""
    history = (
        *((i * 95_000_000, (0.228, 0.37 + i % 2 * 0.003)) for i in range(9)),
        (860_000_000, (0.201, 0.43)),
        (952_000_000, (0.243, 0.444)),
    )
    assert_that(
        Motion(history)(),
        equal_to((*history[-1], (0.0, 0.0), False)),
        "The stationary target did not remain stopped across a point shift",
    )


@pytest.mark.parametrize("moving", [True, False])
def test_a_shift_preserves_consistent_motion_until_the_next_full_fit(
    *,
    moving: bool,
) -> None:
    """Replay the second loss in partitioned with four frames after a shift."""
    points = (
        (2.99088, 1.04941),
        (3.00834, 1.05022),
        (3.02478, 1.05094),
        (3.04259, 1.05241),
        (3.05920, 1.05333),
        (3.07700, 1.05562),
        (3.08002, 1.06739),
        (3.08946, 1.07411),
        (3.10000, 1.07619),
        (3.06731, 1.12860),
        (3.08577, 1.13027),
        (3.10415, 1.13012),
        (3.12327, 1.12944),
        (3.14017, 1.13102),
    )
    samples = points if moving else (*points[:10], *((points[9],) * 4))
    history = tuple(
        (15_912_000_000 + i * 68_000_000, p) for i, p in enumerate(samples)
    )
    velocity = Motion(history[:9]).velocity() if moving else (0.0, 0.0)
    assert_that(
        Motion(history)(),
        equal_to((*history[-1], velocity, moving)),
        "The shift did not distinguish continued travel from a stop",
    )


def test_a_clean_new_leg_takes_priority_over_previous_motion() -> None:
    """A sufficient turn provides a new direction without the old velocity."""
    history = (
        *((i * 95_000_000, (i * 0.0285, 0.37)) for i in range(9)),
        (860_000_000, (0.201, 0.43)),
        (952_000_000, (0.201, 0.47)),
    )
    velocity: Matcher[Sequence[float]] = contains_exactly(
        close_to(0.0, 0.05), close_to(0.4, 0.05)
    )
    assert_that(
        Motion(history)(),
        contains_exactly(*history[-1], velocity, equal_to(obj=True)),
        "An observed turn did not supersede the previous direction",
    )


@pytest.mark.parametrize(
    ("last", "moving"),
    [
        ((2.597376, 0.612076), True),
        ((2.578722, 0.581724), False),
        ((2.579, 0.582), False),
        ((2.5787, 0.5834), False),
        ((2.603, 0.582), False),
        ((2.601, 0.621), False),
        ((2.555, 0.559), False),
    ],
)
def test_a_noisy_shift_needs_consistent_motion_in_every_frame(
    last: tuple[float, float], *, moving: bool
) -> None:
    """Replay the left turn and contrast stops, jitter and a new turn."""
    points = (
        (2.517428, 0.476951),
        (2.517593, 0.491514),
        (2.517510, 0.506312),
        (2.518880, 0.521337),
        (2.519121, 0.536127),
        (2.519349, 0.550656),
        (2.519318, 0.564787),
        (2.517190, 0.578885),
        (2.565813, 0.542920),
        (2.565580, 0.557531),
        (2.578722, 0.581724),
        last,
    )
    history = tuple(
        (13_396_000_000 + i * 68_000_000, point)
        for i, point in enumerate(points)
    )
    velocity = Motion(history[:8]).velocity() if moving else (0.0, 0.0)
    assert_that(
        Motion(history)(),
        equal_to((14_144_000_000, last, velocity, moving)),
        "The shift did not separate motion from conflicting evidence",
    )


def test_a_gap_cannot_extend_the_last_shift_window() -> None:
    """A long interruption cannot supply an earlier velocity for a new leg."""
    history = (
        *((i * 95_000_000, (i * 0.0285, 0.37)) for i in range(9)),
        (1_030_000_000, (0.25, 0.43)),
        (1_122_000_000, (0.302, 0.446)),
    )
    assert_that(
        Motion(history)(),
        equal_to((*history[-1], (0.0, 0.0), False)),
        "An observation gap did not invalidate the estimated shift",
    )


@pytest.mark.parametrize(
    ("gap", "index"),
    [(500_000_000, 0), (500_000_001, 1), (0, 1), (-1, 1)],
)
def test_a_continuous_trail_retains_only_the_last_unbroken_captures(
    gap: int, index: int
) -> None:
    """The observation direction must use the same time window as the map."""
    history = (
        (10, (1.9, 0.2)),
        (10 + gap, (1.4, 0.2)),
        (500_000_010 + gap, (1.6, 0.2)),
    )
    assert_that(
        Motion(history).continuous(),
        equal_to(history[index:]),
        "A capture gap did not bound the continuous trail",
    )
