"""Tests for camera observations that arrive ahead of the robot transform."""

import math
from collections import deque

import pytest
from geometry_msgs.msg import PoseStamped, TransformStamped
from hamcrest import assert_that, equal_to
from rclpy.time import Time
from robocell_sim.robot.implementations.detection.recent import Recent
from robocell_sim.ros.implementations.pose.located import Located
from robocell_sim.ros.implementations.pose.sighted import Sighted
from tf2_ros import Buffer

from test.instant import Instant
from test.kept import Kept


def _transform(offset: int) -> TransformStamped:
    """Move the camera forward at 0.2 m/s and turn at 50 degrees/s."""
    transform = TransformStamped()
    transform.header.frame_id = "odom"
    transform.child_frame_id = "camera"
    transform.header.stamp = Time(
        nanoseconds=(10_000 + offset) * 1_000_000
    ).to_msg()
    transform.transform.translation.x = 0.2 * offset / 1000
    angle = math.radians(50 * offset / 1000)
    transform.transform.rotation.z = math.sin(angle / 2)
    transform.transform.rotation.w = math.cos(angle / 2)
    return transform


def _pending(
    buffer: Buffer, poses: list[PoseStamped], clock: Instant
) -> Located:
    output = Sighted(
        clock,
        (Kept([]), Kept([]), Kept(poses)),
        (17, lambda _: None, lambda _: None),
        [("waiting", 0)],
    )
    camera = Located(buffer, "odom", output, deque(maxlen=4))
    buffer.set_transform(_transform(-10), "test")
    camera(_capture())
    return camera


def _capture() -> PoseStamped:
    observation = PoseStamped()
    observation.header.frame_id = "camera"
    observation.header.stamp = Time(seconds=10).to_msg()
    observation.pose.position.x = 2.0
    observation.pose.orientation.w = 1.0
    return observation


@pytest.mark.parametrize("delay", [50, 100, 200, 500])
def test_located_waits_for_the_transform_at_capture_time(delay: int) -> None:
    """Interpolate the moving camera pose even when a newer TF is available."""
    clock = Instant((10_000 + delay) / 1000)
    poses: list[PoseStamped] = []
    buffer = Buffer()
    camera = _pending(buffer, poses, clock)
    camera.flush(Recent(clock, 500_000_000, 0))
    for offset in (10, delay):
        buffer.set_transform(_transform(offset), "test")
    camera.flush(Recent(clock, 500_000_000, 0))
    assert_that(
        [
            (
                pose.header.stamp,
                round(pose.pose.position.x, 6),
                round(pose.pose.position.y, 6),
            )
            for pose in poses
        ],
        equal_to([(Time(seconds=10).to_msg(), 2.0, 0.0)]),
        "the camera observation was lost or transformed at the wrong time",
    )


def test_located_discards_a_frame_that_expired_while_waiting() -> None:
    """An overdue transform cannot revive a dropped observation."""
    poses: list[PoseStamped] = []
    buffer = Buffer()
    camera = _pending(buffer, poses, Instant(10.51))
    camera.flush(Recent(Instant(10.49), 500_000_000, 0))
    buffer.set_transform(_transform(10), "test")
    camera.flush(Recent(Instant(10.51), 500_000_000, 0))
    camera.flush(lambda _: True)
    assert_that(poses, equal_to([]), "the expired camera pose was published")
