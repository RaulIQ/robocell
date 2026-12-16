#!/usr/bin/env python3
"""Supply reliable visual velocity and adaptive wheel covariance to the EKF."""

from collections import deque
from contextlib import suppress

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rtabmap_msgs.msg import OdomInfo

from robocell_sim.visual_velocity import Velocity, stopped, trusted, wheel_variance


def stamp(message: Odometry | OdomInfo) -> int:
    """Read the sensor timestamp in nanoseconds."""
    time = message.header.stamp
    return time.sec * 1_000_000_000 + time.nanosec


def velocity(message: Odometry) -> Velocity:
    """Read longitudinal motion in the robot base frame."""
    return Velocity(
        stamp(message) / 1e9,
        message.twist.twist.linear.x,
        message.twist.twist.angular.z,
        message.twist.covariance[0],
    )


def fusion(node: Node) -> None:
    """Join RGB-D tracking and velocity by sensor time before forwarding them."""
    wheels = node.create_publisher(Odometry, "/fusion/wheel", 10)
    visuals = node.create_publisher(Odometry, "/fusion/visual", 10)
    history: deque[Velocity] = deque(maxlen=50)
    evidence: deque[Velocity] = deque(maxlen=2)
    frames: dict[int, Odometry] = {}
    reports: dict[int, OdomInfo] = {}
    previous = -1

    def wheel(message: Odometry) -> None:
        motion = velocity(message)
        history.append(motion)
        message.twist.covariance[0] = wheel_variance(motion, tuple(evidence))
        wheels.publish(message)

    def fuse(moment: int) -> None:
        """Match visual velocity to wheel motion at the time of capture."""
        nonlocal previous
        if moment <= previous or moment not in frames or moment not in reports:
            return
        message = frames.pop(moment)
        report = reports.pop(moment)
        previous = moment
        motion = velocity(message)
        age = node.get_clock().now().nanoseconds - moment
        if not (
            0 <= age <= 650_000_000
            and message.child_frame_id == "base_footprint"
            and trusted(motion, report.inliers, report.lost)
        ):
            evidence.clear()
            return
        wheel = next(
            (sample for sample in reversed(history) if sample.stamp <= motion.stamp),
            None,
        )
        if wheel is None or motion.stamp - wheel.stamp >= 0.05:
            evidence.clear()
        elif stopped(wheel, motion):
            evidence.append(motion)
        elif len(evidence) < 2 or not stopped(wheel, motion, limit=wheel.forward / 2):
            evidence.clear()
        message.twist.covariance[0] = max(motion.variance, 0.0001)
        visuals.publish(message)

    def frame(message: Odometry) -> None:
        moment = stamp(message)
        frames[moment] = message
        if len(frames) > 16:
            del frames[min(frames)]
        fuse(moment)

    def tracking(message: OdomInfo) -> None:
        nonlocal previous
        moment = stamp(message)
        if message.lost and moment > previous:
            evidence.clear()
            previous = moment
            return
        reports[moment] = message
        if len(reports) > 16:
            del reports[min(reports)]
        fuse(moment)

    node.create_subscription(
        Odometry, "/wheel/odometry", wheel, qos_profile_sensor_data
    )
    node.create_subscription(
        Odometry, "/visual/odometry", frame, qos_profile_sensor_data
    )
    node.create_subscription(OdomInfo, "/odom_info", tracking, qos_profile_sensor_data)


def main() -> None:
    """Run the visual and wheel velocity relay."""
    rclpy.init()
    node = rclpy.create_node("visual_fusion")
    fusion(node)
    with suppress(KeyboardInterrupt, ExternalShutdownException):
        rclpy.spin(node)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
