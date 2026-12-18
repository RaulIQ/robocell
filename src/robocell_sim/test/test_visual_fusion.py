"""Sensor time at the EKF inputs during slip and renewed motion."""

import secrets
import time
from collections.abc import Callable

import pytest
from hamcrest import assert_that, equal_to
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from robocell_sim.ros.messages import Clock, Odometry
from robocell_sim.visual_fusion import Fusion
from rtabmap_msgs.msg import OdomInfo


def moving(moment: int, speed: float) -> Odometry:
    """Build an odometry sample for a moving robot."""
    message = Odometry(child_frame_id="base_footprint")
    message.header.stamp = Time(nanoseconds=moment).to_msg()
    message.twist.twist.linear.x = speed
    message.twist.covariance[0] = 0.0002
    return message


def advance(node: Node, moment: int) -> None:
    """Deliver simulated time to the node."""
    receive = {item.topic_name: item.callback for item in node.subscriptions}
    receive["/clock"](Clock(clock=Time(nanoseconds=moment).to_msg()))


def created_node(delay: int) -> Node:
    """Connect the relay to a simulated ROS clock."""
    context = Context()
    context.init(domain_id=secrets.randbelow(102))
    node = Node(
        f"fusion{secrets.token_hex(4)}",
        context=context,
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    Fusion(node)()
    advance(node, 10_000_000_000 + delay * 1_000_000)
    return node


def outputs(node: Node) -> tuple[list[int], list[float]]:
    """Record the two EKF inputs."""
    visuals: list[int] = []
    wheels: list[float] = []

    def visual(msg: Odometry) -> None:
        visuals.append(Time.from_msg(msg.header.stamp).nanoseconds)

    def wheel(msg: Odometry) -> None:
        wheels.append(msg.twist.covariance[0])

    node.create_subscription(Odometry, "/fusion/visual", visual, 10)
    node.create_subscription(
        Odometry,
        "/fusion/wheel",
        wheel,
        10,
    )
    return visuals, wheels


def drive_robot(
    node: Node, wheel: float, speeds: tuple[float, float, float]
) -> None:
    """Drive robot."""
    receive = {s.topic_name: s.callback for s in node.subscriptions}
    for moment, speed in zip(
        (9_910_000_000, 10_000_000_000, 10_040_000_000), speeds, strict=True
    ):
        receive["/wheel/odometry"](moving(moment, wheel))
        image = moving(moment, speed)
        info = OdomInfo(header=image.header, inliers=57, lost=False)
        receive["/odom_info"](info)
        receive["/visual/odometry"](image)
    for moment in (10_045_000_000, 10_570_000_000):
        receive["/wheel/odometry"](moving(moment, wheel))


def replay(
    delay: int, drive: Callable[[Node], None], expected: tuple[int, int]
) -> tuple[list[int], list[float]]:
    """Run delayed sensor callbacks and collect fused wheel variances."""
    node = created_node(delay)
    visuals, wheels = outputs(node)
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
        replay(
            delay,
            lambda node: drive_robot(node, 0.18, (0.0, 0.0, 0.17)),
            (3, 5),
        ),
        equal_to(
            (
                [9_910_000_000, 10_000_000_000, 10_040_000_000],
                [0.0002, 0.0002, 1.0, 0.0002, 0.0002],
            )
        ),
        "fusion did not preserve timestamps and restore wheel trust",
    )


def impact(speeds: tuple[float, float, float]) -> list[float]:
    """Measure wheel confidence during a simulated collision."""
    return replay(190, lambda node: drive_robot(node, 0.253, speeds), (3, 5))[1]


def test_one_noisy_frame_cannot_cancel_or_extend_confirmed_slip() -> None:
    """Keep both stops until the older capture expires during an outage."""
    assert_that(
        impact((-0.012, 0.005, 0.0485)),
        equal_to([0.0002, 0.0002, 1.0, 1.0, 0.0002]),
        "a noisy frame did not preserve the two recorded stops",
    )


def test_one_noisy_frame_cannot_join_two_isolated_stops() -> None:
    """Require consecutive stops before reducing wheel trust."""
    assert_that(
        impact((-0.012, 0.0485, 0.005)),
        equal_to([0.0002] * 5),
        "slip detection did not reject an ambiguous speed",
    )


def test_motion_at_half_the_wheel_speed_restores_wheel_trust() -> None:
    """Release confirmed slip as soon as the camera sees substantial travel."""
    assert_that(
        impact((-0.012, 0.005, 0.1265)),
        equal_to([0.0002, 0.0002, 1.0, 0.0002, 0.0002]),
        "renewed motion did not restore wheel trust",
    )


def late(node: Node) -> None:
    """Deliver one report after a newer frame has been processed."""
    receive = {s.topic_name: s.callback for s in node.subscriptions}
    for moment, part in (
        (9, "both"),
        (9.94, "frame"),
        (10, "both"),
        (9.94, "report"),
        (10.13, "both"),
    ):
        image = moving(round(moment * 1e9), 0.13)
        if part != "report":
            receive["/visual/odometry"](image)
        if part != "frame":
            receive["/odom_info"](OdomInfo(header=image.header, inliers=48))


def test_expired_frames_and_late_reports_cannot_rewind_visual_time() -> None:
    """A missing report must not delay or supersede a newer velocity."""
    assert_that(
        replay(200, late, (2, 0))[0],
        equal_to([10_000_000_000, 10_130_000_000]),
        "fusion did not reject stale or unordered frames",
    )


def turn_robot(node: Node) -> None:
    """Turn robot."""
    receive = {s.topic_name: s.callback for s in node.subscriptions}
    for moment, lost, features, inliers in (
        (9_708_000_000, True, 0, 0),
        (9_776_000_000, True, 4, 0),
        (9_844_000_000, False, 44, 19),
        (9_912_000_000, False, 46, 20),
    ):
        image = moving(moment, 0.006)
        receive["/odom_info"](
            OdomInfo(
                header=image.header,
                features=features,
                inliers=inliers,
                lost=lost,
            )
        )
        if inliers:
            receive["/visual/odometry"](image)


def test_home_turn_resumes_on_the_first_velocity_with_twenty_inliers() -> None:
    """Keep the first reliable capture after a featureless wall."""
    assert_that(
        replay(37, turn_robot, (1, 0))[0],
        equal_to([9_912_000_000]),
        "fusion did not start at the first reliable velocity",
    )


def drive(node: Node) -> None:
    """Simulate a gap between visual observations."""
    receive = {item.topic_name: item.callback for item in node.subscriptions}
    for moment, speed in (
        (1_000, 0.0),
        (1_136, 0.0),
        (1_680, 0.05),
        (1_748, 0.0),
    ):
        stamp = moment * 1_000_000
        advance(node, stamp)
        receive["/wheel/odometry"](moving(stamp, 0.25))
        image = moving(stamp, speed)
        receive["/odom_info"](OdomInfo(header=image.header, inliers=57))
        receive["/visual/odometry"](image)
    receive["/wheel/odometry"](moving(1_760_000_000, 0.25))


def test_expired_slip_cannot_bridge_an_ambiguous_measurement() -> None:
    """Expired slip cannot bridge an ambiguous measurement."""
    assert_that(
        replay(37, drive, (4, 5))[1],
        equal_to([0.0002] * 5),
        "expired evidence did not separate the two stops",
    )
