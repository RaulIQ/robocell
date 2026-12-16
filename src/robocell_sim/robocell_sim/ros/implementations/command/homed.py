"""Home goals anchored to the SLAM map."""

from collections.abc import Callable
from dataclasses import dataclass
from typing import final, override

from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_pose_stamped  # type: ignore[import-untyped]

from robocell_sim.robot.implementations.detection.recent import Recent
from robocell_sim.ros.interfaces.home import Home
from robocell_sim.ros.messages import (
    Buffer,
    Header,
    PoseStamped,
    TransformException,
)

HOME_MAP_TIMEOUT = 3_000_000_000
HOME_MAP_SKEW = 500_000_000


def goal(pose: PoseStamped) -> NavigateToPose.Goal:
    """Select the Home behavior tree that routes the robot to its start pose."""
    return NavigateToPose.Goal(
        pose=pose,
        behavior_tree=f"{get_package_share_directory('robocell_sim')}/config/home.xml",
    )


@final
@dataclass(frozen=True)
class Homed(Home):
    """Retain the initial map pose during replanning."""

    _buffer: Buffer
    _topic: Callable[[PoseStamped], None]
    _spawn: list[PoseStamped]
    _recent: Recent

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
    def available(self) -> bool:
        """Accept only a recently published map-to-odometry transform."""
        try:
            transform = self._buffer.lookup_transform("map", "odom", Time())
        except TransformException:
            return False
        return self._recent(Time.from_msg(transform.header.stamp).nanoseconds)

    @override
    def home(self) -> None:
        """Send the recorded start pose only while SLAM is available."""
        if self._spawn and self.available():
            self._topic(self._spawn[0])
