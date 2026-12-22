"""Tests for returning to the initial pose through the current SLAM map."""

from collections.abc import Iterator
from concurrent.futures import Future
from dataclasses import dataclass
from typing import final, override

import pytest
from geometry_msgs.msg import TransformStamped
from hamcrest import assert_that, equal_to
from rclpy.time import Time
from robocell_sim.robot.implementations.detection.recent import Recent
from robocell_sim.ros.implementations.command.homed import (
    HOME_MAP_SKEW,
    HOME_MAP_TIMEOUT,
    Homed,
)
from robocell_sim.ros.implementations.command.navigated import Goal
from robocell_sim.ros.interfaces.transforms import Transforms
from robocell_sim.ros.messages import Buffer, Header, PoseStamped

from test.instant import Instant


def mapped(stamp: int, x: float = 0.0) -> TransformStamped:
    """Create a map correction at an explicit ROS timestamp."""
    transform = TransformStamped(
        header=Header(stamp=Time(nanoseconds=stamp).to_msg(), frame_id="map"),
        child_frame_id="odom",
    )
    transform.transform.translation.x = x
    transform.transform.rotation.w = 1.0
    return transform


def origin() -> tuple[Buffer, TransformStamped]:
    """Place the odometry origin in the initial map."""
    buffer = Buffer()
    transform = TransformStamped(
        header=Header(frame_id="map"), child_frame_id="odom"
    )
    transform.transform.translation.x = 1.0
    transform.transform.translation.y = 2.0
    transform.transform.rotation.w = 1.0
    buffer.set_transform_static(transform, "test")
    return buffer, transform


@final
@dataclass(frozen=True)
class Corrections(Transforms):
    """Expose a new SLAM correction at each lookup."""

    _samples: Iterator[TransformStamped]

    @override
    def lookup_transform(
        self, target_frame: str, source_frame: str, time: Time
    ) -> TransformStamped:
        """Return the next map transform."""
        return next(self._samples)


def paused(buffer: Transforms, poses: list[PoseStamped]) -> Homed:
    """Hold ROS time at fifteen seconds while map updates arrive."""
    return Homed(
        buffer,
        poses.append,
        Future(),
        Recent(Instant(15.0), HOME_MAP_TIMEOUT, HOME_MAP_SKEW),
    )


def interrupted(buffer: Buffer, poses: list[PoseStamped]) -> Homed:
    """Request Home while the map is absent and then out of date."""
    home = paused(buffer, poses)
    home.observe()
    buffer.set_transform(mapped(14_900_000_000, 2.4), "test")
    home.observe()
    buffer.clear()
    home.home()
    buffer.set_transform(mapped(11_999_999_999, 3.2), "test")
    home.home()
    return home


def test_home_keeps_the_first_fresh_origin_after_a_map_correction() -> None:
    """A stale transform cannot displace the first usable map origin."""
    buffer = Buffer()
    poses: list[PoseStamped] = []
    home = paused(buffer, poses)
    buffer.set_transform(mapped(10_000_000_000, 5.0), "test")
    home.observe()
    for stamp, x in ((15_000_000_000, 1.0), (15_100_000_000, -2.7)):
        buffer.set_transform(mapped(stamp, x), "test")
        home.observe()
        home.home()
    assert_that(
        [(pose.header.frame_id, pose.pose.position.x) for pose in poses],
        equal_to([("map", 1.0), ("map", 1.0)]),
        "Home did not keep the first fresh map origin",
    )


@pytest.mark.parametrize(
    ("stamp", "expected"),
    [
        (11_999_999_999, []),
        (12_000_000_000, [4.3]),
        (15_500_000_000, [4.3]),
        (15_500_000_001, []),
    ],
)
def test_home_validates_the_exact_transform_it_saves(
    stamp: int, expected: list[float]
) -> None:
    """A fresh lookup at dispatch cannot validate an invalid origin."""
    poses: list[PoseStamped] = []
    home = paused(
        Corrections(iter((mapped(stamp, 4.3), mapped(15_000_000_000, 2.8)))),
        poses,
    )
    home.observe()
    home.home()
    assert_that(
        [pose.pose.position.x for pose in poses],
        equal_to(expected),
        "Home did not apply the age limits to the initial transform",
    )


def test_home_waits_for_slam_to_resume_before_reusing_the_origin() -> None:
    """Missing and stale updates block dispatch without replacing the goal."""
    buffer = Buffer()
    poses: list[PoseStamped] = []
    home = interrupted(buffer, poses)
    pending = len(poses)
    buffer.set_transform(mapped(15_000_000_000, 1.7), "test")
    home.observe()
    home.home()
    assert_that(
        (pending, [pose.pose.position.x for pose in poses]),
        equal_to((0, [2.4])),
        "Home did not resume once with the original goal",
    )


def test_homed_keeps_the_goal_anchored_in_the_slam_map() -> None:
    """Keep the spawn pose from before the localization correction."""
    buffer, transform = origin()
    poses: list[PoseStamped] = []
    home = Homed(
        buffer, poses.append, Future(), Recent(Instant(0.0), 3_000_000_000)
    )
    home.observe()
    transform.transform.translation.x, transform.transform.translation.y = (
        -3.2,
        5.4,
    )
    buffer.set_transform_static(transform, "test")
    home.observe()
    home.home()
    assert_that(
        (
            poses[0].header.frame_id,
            poses[0].pose.position.x,
            poses[0].pose.position.y,
        ),
        equal_to(("map", 1.0, 2.0)),
        "the home goal did not retain the spawn position",
    )


def test_home_sends_the_map_pose_with_its_own_navigation_tree(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Home sends the map pose with its own navigation tree."""
    monkeypatch.setenv("ROS_PYTHON_CHECK_FIELDS", "1")
    pose = PoseStamped(header=Header(frame_id="map"))
    message = Goal(pose)("home")
    assert_that(
        (message.pose, message.behavior_tree.endswith("/config/home.xml")),
        equal_to((pose, True)),
        "Home did not keep its map pose and navigation tree",
    )


def test_homed_waits_for_a_map_transform() -> None:
    """A map-less robot cannot be given a misleading home goal."""
    poses: list[PoseStamped] = []
    Homed(
        Buffer(),
        poses.append,
        Future(),
        Recent(Instant(0.0), 3_000_000_000),
    ).home()
    assert_that(
        poses,
        equal_to([]),
        "the home goal was not blocked without a map transform",
    )


def test_homed_rejects_a_stale_map_transform() -> None:
    """A retained transform cannot authorize Home after SLAM stops."""
    buffer = Buffer()
    buffer.set_transform(mapped(12_000_000_000), "test")
    poses: list[PoseStamped] = []
    home = Homed(
        buffer, poses.append, Future(), Recent(Instant(12.5), 400_000_000)
    )
    home.observe()
    home.home()
    assert_that(
        poses,
        equal_to([]),
        "a stale map transform did not block the home goal",
    )


def test_homed_accepts_a_map_transform_within_clock_skew() -> None:
    """A sensor timestamp can slightly lead the panel clock."""
    buffer = Buffer()
    buffer.set_transform(mapped(12_600_000_000), "test")
    poses: list[PoseStamped] = []
    home = Homed(
        buffer,
        poses.append,
        Future(),
        Recent(Instant(12.5), 400_000_000, 200_000_000),
    )
    home.observe()
    home.home()
    assert_that(
        len(poses),
        equal_to(1),
        "a map transform within clock skew did not authorize Home",
    )


def test_homed_accepts_a_fresh_map_transform_after_a_stale_one() -> None:
    """A new map transform makes Home available again."""
    buffer = Buffer()
    transform = mapped(12_000_000_000)
    buffer.set_transform(transform, "test")
    home = Homed(
        buffer, lambda _: None, Future(), Recent(Instant(12.5), 400_000_000)
    )
    home.observe()
    stale = home.available()
    transform.header.stamp = Time(nanoseconds=12_200_000_000).to_msg()
    buffer.set_transform(transform, "test")
    assert_that(
        (stale, home.available()),
        equal_to((False, True)),
        "a fresh map transform did not restore SLAM availability",
    )
