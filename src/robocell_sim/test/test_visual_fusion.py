"""Sensor time at the EKF inputs during slip and renewed motion."""

import secrets
import time
from collections.abc import Callable

import pytest
from hamcrest import assert_that, equal_to
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from robocell_sim.visual_fusion import fusion, stamp
from rtabmap_msgs.msg import OdomInfo


def _motion(moment: int, speed: float) -> Odometry:
    message = Odometry(child_frame_id="base_footprint")
    message.header.stamp = Time(nanoseconds=moment).to_msg()
    message.twist.twist.linear.x = speed
    message.twist.covariance[0] = 0.0002
    return message


def _node(delay: int) -> Node:
    context = Context()
    context.init(domain_id=secrets.randbelow(102))
    node = Node(
        f"fusion{secrets.token_hex(4)}",
        context=context,
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    fusion(node)
    node.get_clock().set_ros_time_override(
        Time(nanoseconds=10_000_000_000 + delay * 1_000_000)
    )
    return node


def _outputs(node: Node) -> tuple[list[int], list[float]]:
    visuals: list[int] = []
    wheels: list[float] = []
    node.create_subscription(
        Odometry, "/fusion/visual", lambda msg: visuals.append(stamp(msg)), 10
    )
    node.create_subscription(
        Odometry,
        "/fusion/wheel",
        lambda msg: wheels.append(msg.twist.covariance[0]),
        10,
    )
    return visuals, wheels


def _drive(node: Node) -> None:
    receive = {s.topic_name: s.callback for s in node.subscriptions}
    for moment, speed in (
        (9_910_000_000, 0.0),
        (10_000_000_000, 0.0),
        (10_040_000_000, 0.17),
    ):
        receive["/wheel/odometry"](_motion(moment, 0.18))
        image = _motion(moment, speed)
        info = OdomInfo(header=image.header, inliers=57, lost=False)
        receive["/odom_info"](info)
        receive["/visual/odometry"](image)
    receive["/wheel/odometry"](_motion(10_045_000_000, 0.18))


def _replay(
    delay: int, drive: Callable[[Node], None], expected: tuple[int, int]
) -> tuple[list[int], list[float]]:
    node = _node(delay)
    visuals, wheels = _outputs(node)
    executor = SingleThreadedExecutor(context=node.context)
    executor.add_node(node)
    drive(node)
    deadline = time.monotonic() + 2.0
    while (
        len(visuals),
        len(wheels),
    ) != expected and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)
    return visuals, wheels


@pytest.mark.parametrize("delay", [50, 100, 200, 500])
def test_slip_and_release_keep_the_camera_timestamps(delay: int) -> None:
    """A delayed stop must precede the next moving frame in the EKF."""
    assert_that(
        _replay(delay, _drive, (3, 4)),
        equal_to(
            (
                [9_910_000_000, 10_000_000_000, 10_040_000_000],
                [0.0002, 0.0002, 1.0, 0.0002],
            )
        ),
        "fusion changed capture time or failed to restore wheel confidence",
    )


def _late(node: Node) -> None:
    receive = {s.topic_name: s.callback for s in node.subscriptions}
    for moment, part in (
        (9, "both"),
        (9.94, "frame"),
        (10, "both"),
        (9.94, "report"),
        (10.13, "both"),
    ):
        image = _motion(round(moment * 1e9), 0.13)
        if part != "report":
            receive["/visual/odometry"](image)
        if part != "frame":
            receive["/odom_info"](OdomInfo(header=image.header, inliers=48))


def test_expired_frames_and_late_reports_cannot_rewind_visual_time() -> None:
    """A missing report must not delay or supersede a newer velocity."""
    assert_that(
        _replay(200, _late, (2, 0))[0],
        equal_to([10_000_000_000, 10_130_000_000]),
        "fusion forwarded an expired or out-of-order frame",
    )
