"""Cube position relative to the robot and its spawn point."""

import math
from dataclasses import dataclass
from typing import Protocol, final, override

from geometry_msgs.msg import PoseStamped, Vector3
from rclpy.time import Time
from std_msgs.msg import ColorRGBA  # type: ignore[import-untyped]  # Jazzy ships this module without typing information
from visualization_msgs.msg import Marker  # type: ignore[import-untyped]  # Jazzy ships this module without typing information


class _Cube(Protocol):
    """Express a cube position relative to an observer."""

    def pose(self, origin: tuple[float, float, float]) -> PoseStamped: ...
    def marker(
        self,
        robot: tuple[float, float, float],
        moment: float,
        size: tuple[float, float, float],
        height: float,
    ) -> Marker: ...


@final
@dataclass(frozen=True)
class Cube(_Cube):
    """Express a cube position relative to an observer."""

    _world: tuple[float, float, float]

    @override
    def pose(self, origin: tuple[float, float, float]) -> PoseStamped:
        """Express the world pose relative to the robot spawn pose."""
        x, y, heading = self._world
        ox, oy, yaw = origin
        goal = PoseStamped()
        goal.header.frame_id = "odom"
        goal.pose.position.x = math.cos(yaw) * (x - ox) + math.sin(yaw) * (
            y - oy
        )
        goal.pose.position.y = -math.sin(yaw) * (x - ox) + math.cos(yaw) * (
            y - oy
        )
        goal.pose.orientation.z = math.sin((heading - yaw) / 2)
        goal.pose.orientation.w = math.cos((heading - yaw) / 2)
        return goal

    @override
    def marker(
        self,
        robot: tuple[float, float, float],
        moment: float,
        size: tuple[float, float, float],
        height: float,
    ) -> Marker:
        """Show the prop at its physical position relative to the robot."""
        goal = self.pose(robot)
        goal.header.frame_id = "base_footprint"
        goal.header.stamp = Time(nanoseconds=round(moment * 1e9)).to_msg()
        goal.pose.position.z = height
        return Marker(
            header=goal.header,
            ns="cube",
            type=Marker.CUBE,
            pose=goal.pose,
            scale=Vector3(x=size[0], y=size[1], z=size[2]),
            color=ColorRGBA(r=1.0, g=0.35, b=0.05, a=1.0),
        )
