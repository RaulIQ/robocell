"""Planar coordinates from a ROS transform."""

from dataclasses import dataclass
from math import atan2, cos, sin
from typing import final, override

from robocell_sim.robot.interfaces.searching import Point
from robocell_sim.ros.interfaces.coordinates import Coordinates
from robocell_sim.ros.messages import Transform


@final
@dataclass(frozen=True)
class Planar(Coordinates):
    """Rotate and translate navigation points between frames."""

    _transform: Transform

    @override
    def forward(self, point: Point) -> Point:
        yaw = self.yaw()
        offset = self._transform.translation
        return (
            offset.x + cos(yaw) * point[0] - sin(yaw) * point[1],
            offset.y + sin(yaw) * point[0] + cos(yaw) * point[1],
        )

    @override
    def inverse(self, point: Point) -> Point:
        yaw = self.yaw()
        x = point[0] - self._transform.translation.x
        y = point[1] - self._transform.translation.y
        return cos(yaw) * x + sin(yaw) * y, -sin(yaw) * x + cos(yaw) * y

    @override
    def yaw(self) -> float:
        rotation = self._transform.rotation
        return atan2(2 * (rotation.w * rotation.z), 1 - 2 * rotation.z**2)
