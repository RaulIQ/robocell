"""Home goals anchored to the SLAM map."""

from collections.abc import Callable
from concurrent.futures import Future
from dataclasses import dataclass
from typing import final, override

from rclpy.time import Time
from tf2_geometry_msgs import do_transform_pose_stamped  # type: ignore[import-untyped]

from robocell_sim.robot.implementations.detection.recent import Recent
from robocell_sim.ros.interfaces.home import Home
from robocell_sim.ros.interfaces.transforms import Transforms
from robocell_sim.ros.messages import Header, PoseStamped, TransformException

HOME_MAP_TIMEOUT = 3_000_000_000
HOME_MAP_SKEW = 500_000_000


@final
@dataclass(frozen=True)
class Homed(Home):
    """Retain the initial map pose during replanning."""

    _buffer: Transforms
    _topic: Callable[[PoseStamped], None]
    _spawn: Future[PoseStamped]
    _recent: Recent

    @override
    def observe(self) -> None:
        """Save the odometry origin in the first fresh map frame."""
        if self._spawn.done():
            return
        try:
            transform = self._buffer.lookup_transform("map", "odom", Time())
        except TransformException:
            return
        if self._recent(Time.from_msg(transform.header.stamp).nanoseconds):
            goal = do_transform_pose_stamped(
                PoseStamped(header=Header(frame_id="odom")), transform
            )
            goal.header = Header(frame_id=transform.header.frame_id)
            self._spawn.set_result(goal)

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
        if self._spawn.done() and self.available():
            self._topic(self._spawn.result(timeout=0))
