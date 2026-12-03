"""Tests for camera observations that arrive ahead of the robot transform."""

from collections import deque

from geometry_msgs.msg import PoseStamped, TransformStamped
from hamcrest import assert_that, equal_to
from rclpy.time import Time
from robocell_sim.ros.implementations.pose.located import Located
from robocell_sim.ros.implementations.pose.sighted import Sighted
from tf2_ros import Buffer

from test.instant import Instant
from test.kept import Kept


def test_located_waits_for_the_transform_at_capture_time() -> None:
    poses: list[PoseStamped] = []
    output = Sighted(
        Instant(4.21), (Kept([]), Kept([]), Kept(poses)),
        (17, lambda _: None, lambda _: None), [("waiting", 0)],
    )
    buffer = Buffer()
    transform = TransformStamped()
    transform.header.frame_id = "odom"
    transform.child_frame_id = "camera"
    transform.transform.rotation.w = 1.0
    transform.header.stamp = Time(seconds=4).to_msg()
    buffer.set_transform(transform, "test")
    camera = Located(buffer, "odom", output, deque(maxlen=4))
    observation = PoseStamped()
    observation.header.frame_id = "camera"
    observation.header.stamp = Time(seconds=4.2).to_msg()
    camera(observation)
    camera.flush(lambda _: True)
    transform.header.stamp = Time(seconds=4.3).to_msg()
    buffer.set_transform(transform, "test")
    camera.flush(lambda _: True)
    assert_that(
        [pose.header.stamp for pose in poses], equal_to([observation.header.stamp]),
        "the camera observation was lost or transformed at the wrong time",
    )


def test_located_discards_a_frame_that_expired_while_waiting() -> None:
    poses: list[PoseStamped] = []
    output = Sighted(
        Instant(4.91), (Kept([]), Kept([]), Kept(poses)),
        (17, lambda _: None, lambda _: None), [("waiting", 0)],
    )
    camera = Located(Buffer(), "camera", output, deque(maxlen=4))
    observation = PoseStamped()
    observation.header.frame_id = "camera"
    observation.header.stamp = Time(seconds=4.2).to_msg()
    camera(observation)
    camera.flush(lambda _: False)
    camera.flush(lambda _: True)
    assert_that(poses, equal_to([]), "the expired camera pose was published")
