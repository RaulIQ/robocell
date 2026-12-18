#!/usr/bin/env python3
"""Odometry that reckons the pose of the robot from /joint_states alone."""

import contextlib
import queue

import rclpy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Header  # type: ignore[import-untyped]  # ROS generates message modules without types

from robocell_sim.robot.implementations.drive.differential import Differential
from robocell_sim.robot.implementations.odometry.parked import Parked
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.implementations.odometry.updated import Updated
from robocell_sim.ros.implementations.settings.declared import Declared
from robocell_sim.ros.implementations.wiring.geared import Geared

rclpy.init()
node = rclpy.create_node("odometry")
settings = Declared(node)
resolution = settings.whole("resolution", 4096)
wheels = (
    settings.text("left_joint", "wheel_left_joint"),
    settings.text("right_joint", "wheel_right_joint"),
)
frame = settings.text("odom_frame", "odom")
child = settings.text("base_frame", "base_footprint")
drive = Differential(
    settings.number("wheel_radius", 0.033),
    settings.number("wheel_separation", 0.288),
)
variances = (
    settings.number("linear_variance", 7.1e-6),
    settings.number("angular_variance", 7.9e-5),
)
counts: queue.SimpleQueue[tuple[int, int, float, Header]] = queue.SimpleQueue()
instruments = Geared(node, wheels, resolution, frame)
instruments.count(counts)
pose = instruments.pose()
updated = Updated(
    counts,
    Latest((Parked(drive, resolution, (0.0, 0.0, 0.0)),)),
    child,
    (pose, variances),
)
with contextlib.suppress(KeyboardInterrupt, ExternalShutdownException):
    while node.context.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        updated.publish()
node.context.try_shutdown()
