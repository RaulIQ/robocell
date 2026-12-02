"""Tests for returning to the initial pose through the current SLAM map."""

from geometry_msgs.msg import TransformStamped  # type: ignore[import-untyped]
from hamcrest import assert_that, equal_to
from rclpy.time import Time
from robocell_sim.robot.implementations.detection.recent import Recent
from robocell_sim.ros.implementations.command.homed import (
    HOME_CONTROLLER,
    HOME_TREE,
    Homed,
)
from robocell_sim.ros.messages import Buffer, Header, PoseStamped

from test.instant import Instant


def mapped(stamp: int) -> TransformStamped:
    """Create a map correction at an explicit ROS timestamp."""
    transform = TransformStamped(
        header=Header(stamp=Time(nanoseconds=stamp).to_msg(), frame_id="map"),
        child_frame_id="odom",
    )
    transform.transform.rotation.w = 1.0
    return transform


def test_homed_keeps_the_goal_anchored_in_the_slam_map() -> None:
    """Keep the spawn pose from before the localization correction."""
    buffer = Buffer()
    transform = TransformStamped(
        header=Header(frame_id="map"), child_frame_id="odom"
    )
    transform.transform.translation.x = 1.0
    transform.transform.translation.y = 2.0
    transform.transform.rotation.w = 1.0
    buffer.set_transform_static(transform, "test")
    poses: list[PoseStamped] = []
    home = Homed(buffer, poses.append, [], Recent(Instant(0.0), 3_000_000_000))
    home.observe()
    transform.transform.translation.x = -3.2
    transform.transform.translation.y = 5.4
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


def test_home_uses_its_own_controller_without_target_scoring() -> None:
    """Home cannot let ArUco override its navigation goal."""
    assert_that(
        (HOME_CONTROLLER, HOME_TREE.endswith("/config/home.xml")),
        equal_to(("HomePath", True)),
        "the home action did not select the independent controller",
    )


def test_homed_waits_for_a_map_transform() -> None:
    """A map-less robot cannot be given a misleading home goal."""
    poses: list[PoseStamped] = []
    Homed(
        Buffer(), poses.append, [], Recent(Instant(0.0), 3_000_000_000),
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
    home = Homed(buffer, poses.append, [], Recent(Instant(12.5), 400_000_000))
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
        [],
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
    poses: list[PoseStamped] = []
    home = Homed(buffer, poses.append, [], Recent(Instant(12.5), 400_000_000))
    home.observe()
    stale = home.available()
    transform.header.stamp = Time(nanoseconds=12_200_000_000).to_msg()
    buffer.set_transform(transform, "test")
    assert_that(
        (stale, home.available()),
        equal_to((False, True)),
        "a fresh map transform did not restore SLAM availability",
    )
