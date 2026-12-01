"""Home goals anchored to the SLAM map."""

import math
from collections.abc import Callable
from dataclasses import dataclass
from typing import final, override

from ament_index_python.packages import get_package_share_directory
from rclpy.time import Time

from robocell_sim.display.interfaces.follow_view import FollowView
from robocell_sim.ros.interfaces.home import Home
from robocell_sim.ros.messages import (
    Buffer,
    PoseStamped,
    TransformException,
)

HOME_CONTROLLER = "HomePath"
HOME_TREE = f"{get_package_share_directory('robocell_sim')}/config/home.xml"


def origin(yaw: float) -> PoseStamped:
    """Express the initial map position and heading as a goal."""
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.pose.orientation.z = math.sin(yaw / 2)
    pose.pose.orientation.w = math.cos(yaw / 2)
    return pose


@final
@dataclass(frozen=True)
class Homed(Home):
    """Retain the initial map pose during replanning."""

    _buffer: Buffer
    _topic: Callable[[PoseStamped], None]
    _view: FollowView
    _yaw: float

    @override
    def home(self) -> None:
        """Send the map origin as a goal only with a valid transform."""
        pose = origin(self._yaw)
        try:
            self._buffer.lookup_transform("map", "odom", Time())
        except TransformException:
            self._view.status("Home map unavailable")
            return
        self._topic(pose)
        self._view.status("Returning home")
