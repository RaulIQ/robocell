"""Inputs to the goal planner on a single ROS event loop."""

from typing import Protocol, TypeVar

from rclpy.node import Node

from robocell_sim.robot.interfaces.clock import Clock
from robocell_sim.robot.interfaces.searching import Point
from robocell_sim.ros.messages import PoseStamped

Signal_contra = TypeVar("Signal_contra", contravariant=True)


class Tracking(Protocol[Signal_contra]):
    """Translate operator, camera and navigation events into search inputs."""

    def enable(self, clock: Clock, message: Signal_contra) -> None:
        """Receive a Follow request."""
        ...

    def remember(self, message: PoseStamped) -> None:
        """Offer a camera observation."""
        ...

    def reject(self, message: PoseStamped) -> None:
        """Report a failed viewpoint."""
        ...

    def seek(self, distance: float, node: Node) -> None:
        """Advance the search on a simulation tick."""
        ...

    def __call__(self, distance: float, target: Point, robot: Point) -> Point:
        """Offer an approach goal and select its controller."""
        ...
