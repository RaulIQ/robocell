"""Home goals expressed in the latest SLAM map transform."""

import math
from collections.abc import Callable
from dataclasses import dataclass
from typing import final, override

from ament_index_python.packages import get_package_share_directory
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_pose_stamped  # type: ignore[import-untyped]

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
    """Transform the initial map pose into the rolling navigation frame."""

    _buffer: Buffer
    _topic: Callable[[PoseStamped], None]
    _view: FollowView
    _yaw: float

    @override
    def home(self) -> None:
        """Send the map origin as a goal only with a valid transform."""
        pose = origin(self._yaw)
        try:
            transform = self._buffer.lookup_transform("odom", "map", Time())
        except TransformException:
            self._view.status("Home map unavailable")
            return
        self._topic(do_transform_pose_stamped(pose, transform))
        self._view.status("Returning home")
