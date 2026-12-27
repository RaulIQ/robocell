"""Sensor evidence from the isolated, fixed-step Waffle Pi workshop."""

from contextlib import closing

import pytest
from hamcrest import assert_that, close_to, equal_to
from robocell_sim.corner import Bend


@pytest.mark.parametrize("identity", [0, 1])
def test_the_camera_observes_the_returning_cube(identity: int) -> None:
    """The wall hides a real marker before the cube returns."""
    with closing(Bend()) as workshop:
        readings = [workshop.reset(927, swap=bool(identity))]
        readings.extend(workshop.step(0.04, 0.0) for _ in range(64))
    assert_that(
        [
            tuple(frame and frame[1] and (frame[1][0],))
            for _, _, _, frame in readings[::32]
        ],
        equal_to([(0,), (), (identity,)]),
        "The camera did not distinguish the returning marker",
    )


def test_the_clock_distinguishes_a_missing_frame_from_a_miss() -> None:
    """At 100 ms no camera sample exists yet."""
    with closing(Bend()) as workshop:
        workshop.reset(312, swap=False)
        time, _, _, frame = workshop.step(0.05, 0.7)
    assert_that(
        (time, frame),
        equal_to((0.1, ())),
        "The 100 ms decision did not fall between camera frames",
    )


def test_encoder_travel_reflects_the_requested_velocity() -> None:
    """Real wheels advance the odometry and retain their acceleration lag."""
    with closing(Bend()) as workshop:
        workshop.reset(8941, swap=False)
        for _ in range(10):
            _, pose, _, _ = workshop.step(0.17, 0.0)
    assert_that(
        pose[0],
        close_to(0.15, 0.012),
        "The encoder estimate did not reflect the actuator response",
    )


def test_an_episode_restarts_without_old_frames_poses_or_map() -> None:
    """Both reset and close discard ROS messages and renderer resources."""
    with closing(Bend()) as workshop:
        first = workshop.reset(484, swap=False)
        workshop.step(0.22, -0.8)
        workshop.step(0.22, -0.8)
        middle = workshop.reset(484, swap=False)
        workshop.close()
        workshop.close()
        last = workshop.reset(484, swap=False)
    assert_that(
        (middle, last),
        equal_to((first, first)),
        "An episode did not restore fresh odometry, RGB-D and occupancy",
    )


def test_the_depth_map_cannot_see_behind_the_corner() -> None:
    """Unobserved space remains unknown even though the model owns walls."""
    with closing(Bend()) as workshop:
        _, _, cells, _ = workshop.reset(46, swap=False)
    assert_that(
        (cells[48 * 80 + 50], cells[42 * 80 + 48], cells[40 * 80 + 48]),
        equal_to((-1, 100, 0)),
        "The depth image did not separate unknown, occupied and free space",
    )


def test_contact_latches_stop_until_a_new_session() -> None:
    """The Waffle Pi cannot drive away on a later command after a wall hit."""
    with closing(Bend()) as workshop:
        workshop.reset(928, swap=False)
        for _ in range(20):
            workshop.step(0.0, 0.8)
        for _ in range(24):
            _, pose, _, _ = workshop.step(0.22, 0.0)
        for _ in range(10):
            _, after, _, _ = workshop.step(-0.2, 0.0)
    assert_that(
        after[1],
        close_to(pose[1], 0.003),
        "The wall contact did not inhibit subsequent velocity commands",
    )
