"""Target localization at the acquisition timestamp of a camera frame."""

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from typing import final

from rclpy.time import Time
from tf2_geometry_msgs import do_transform_pose_stamped  # type: ignore[import-untyped]  # Jazzy ships this module without typing information

from robocell_sim.ros.interfaces.sighting import Sighting
from robocell_sim.ros.messages import (
    Buffer,
    ExtrapolationException,
    PoseStamped,
    TransformException,
)


def awaiting(buffer: Buffer, frames: tuple[str, str], stamp: Time) -> bool:
    """Check whether TF has yet to reach the acquisition time."""
    try:
        latest = buffer.lookup_transform(*frames, Time())
    except TransformException:
        return False
    return Time.from_msg(latest.header.stamp) < stamp


@final
@dataclass(frozen=True)
class Located:
    """Transform an observed pose into the navigation frame and report it."""

    _buffer: Buffer
    _frame: str
    _output: Sighting
    _observations: deque[PoseStamped]

    def __call__(self, goal: PoseStamped) -> None:
        """Keep capture timestamps until the corresponding TF is available."""
        self._observations.append(goal)

    def flush(self, recent: Callable[[int], bool]) -> None:
        """Publish fresh observations in order as TF catches up."""
        while self._observations:
            goal = self._observations[0]
            stamp = Time.from_msg(goal.header.stamp)
            if recent(stamp.nanoseconds):
                frames = (self._frame, goal.header.frame_id)
                try:
                    transform = self._buffer.lookup_transform(*frames, stamp)
                except ExtrapolationException as error:
                    if awaiting(self._buffer, frames, stamp):
                        return
                    self._output.unavailable(error)
                except TransformException as error:
                    self._output.unavailable(error)
                else:
                    self._output.publish(do_transform_pose_stamped(goal, transform))
            self._observations.popleft()
