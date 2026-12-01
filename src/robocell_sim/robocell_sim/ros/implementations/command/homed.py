"""Home goals anchored to the SLAM map."""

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
    Header,
    PoseStamped,
    TransformException,
)

HOME_CONTROLLER = "HomePath"
HOME_TREE = f"{get_package_share_directory('robocell_sim')}/config/home.xml"


@final
@dataclass(frozen=True)
class Homed(Home):
    """Retain the initial map pose during replanning."""

    _buffer: Buffer
    _topic: Callable[[PoseStamped], None]
    _view: FollowView
    _spawn: list[PoseStamped]

    @override
    def observe(self) -> None:
        """Save the odometry origin in the first available map frame."""
        if self._spawn:
            return
        try:
            transform = self._buffer.lookup_transform("map", "odom", Time())
        except TransformException:
            return
        pose = PoseStamped(header=Header(frame_id="odom"))
        pose.pose.orientation.w = 1.0
        goal = do_transform_pose_stamped(pose, transform)
        goal.header = Header(frame_id=transform.header.frame_id)
        self._spawn.append(goal)

    @override
    def home(self) -> None:
        """Send the recorded start pose once it is available."""
        if not self._spawn:
            self._view.status("Home map unavailable")
            return
        self._topic(self._spawn[0])
        self._view.status("Returning home")
