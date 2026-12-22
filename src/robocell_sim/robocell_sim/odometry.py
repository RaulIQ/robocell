#!/usr/bin/env python3
"""Odometry that reckons the pose of the robot from /joint_states alone."""

from contextlib import ExitStack, suppress
from dataclasses import dataclass
from queue import SimpleQueue
from typing import TYPE_CHECKING, final

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from robocell_sim.robot.implementations.drive.differential import Differential
from robocell_sim.robot.implementations.odometry.parked import Parked
from robocell_sim.ros.implementations.clock.session import Session
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.implementations.odometry.updated import Updated
from robocell_sim.ros.implementations.settings.declared import Declared
from robocell_sim.ros.implementations.wiring.geared import Geared

if TYPE_CHECKING:
    from robocell_sim.ros.messages import Header


@final
@dataclass(frozen=True)
class _Odometry:
    """Connect wheel feedback to the configured odometry estimate."""

    _node: Node

    def __call__(self) -> Updated:
        """Subscribe to encoder readings and prepare their publication."""
        settings = Declared(self._node)
        resolution = settings.whole("resolution", 4096)
        wheels = (
            settings.text("left_joint", "wheel_left_joint"),
            settings.text("right_joint", "wheel_right_joint"),
        )
        frame = settings.text("odom_frame", "odom")
        drive = Differential(
            settings.number("wheel_radius", 0.033),
            settings.number("wheel_separation", 0.288),
        )
        variances = (
            settings.number("linear_variance", 7.1e-6),
            settings.number("angular_variance", 7.9e-5),
        )
        counts: SimpleQueue[tuple[int, int, float, Header]] = SimpleQueue()
        instruments = Geared(self._node, wheels, resolution, frame)
        instruments.count(counts)
        return Updated(
            counts,
            Latest((Parked(drive, resolution, (0.0, 0.0, 0.0)),)),
            settings.text("base_frame", "base_footprint"),
            (instruments.pose(), variances),
        )


def main() -> None:
    """Publish wheel odometry until ROS stops."""
    with (
        suppress(KeyboardInterrupt, ExternalShutdownException),
        Session() as running,
        ExitStack() as resources,
    ):
        node = rclpy.create_node("odometry")
        resources.callback(node.destroy_node)
        updated = _Odometry(node)()
        while running() and node.context.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            updated.publish()


if __name__ == "__main__":
    main()
