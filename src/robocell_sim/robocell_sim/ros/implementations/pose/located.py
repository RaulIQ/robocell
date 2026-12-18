"""Target localization at the acquisition timestamp of a camera frame."""

from collections.abc import Callable
from dataclasses import dataclass
from typing import Protocol, final, override

from rclpy.time import Time
from tf2_geometry_msgs import do_transform_pose_stamped  # type: ignore[import-untyped]  # Jazzy ships this module without typing information

from robocell_sim.ros.interfaces.sighting import Sighting
from robocell_sim.ros.messages import (
    Buffer,
    ExtrapolationException,
    PoseStamped,
    TransformException,
)


class _Queue(Protocol):
    """Retain camera poses in acquisition order."""

    def append(self, item: PoseStamped, /) -> None: ...
    def popleft(self) -> PoseStamped: ...
    def __len__(self) -> int: ...
    def __getitem__(self, index: int, /) -> PoseStamped: ...


class _Located(Protocol):
    """Transform an observed pose into the navigation frame and report it."""

    def flush(self, recent: Callable[[int], bool]) -> None: ...
    def locate(self, goal: PoseStamped, stamp: Time) -> bool: ...
    def delayed(
        self,
        frames: tuple[str, str],
        stamp: Time,
        error: ExtrapolationException,
    ) -> bool: ...
    def awaiting(self, frames: tuple[str, str], stamp: Time) -> bool: ...


@final
@dataclass(frozen=True)
class Located(_Located):
    """Transform an observed pose into the navigation frame and report it."""

    _buffer: Buffer
    _frame: str
    _output: Sighting
    _observations: _Queue

    def __call__(self, goal: PoseStamped) -> None:
        """Keep capture timestamps until the corresponding TF is available."""
        self._observations.append(goal)

    @override
    def flush(self, recent: Callable[[int], bool]) -> None:
        """Publish fresh observations in order as TF catches up."""
        while self._observations:
            goal = self._observations[0]
            stamp = Time.from_msg(goal.header.stamp)
            if recent(stamp.nanoseconds) and not self.locate(goal, stamp):
                return
            self._observations.popleft()

    @override
    def locate(self, goal: PoseStamped, stamp: Time) -> bool:
        """Consume this frame unless the transform can still arrive."""
        frames = (self._frame, goal.header.frame_id)
        try:
            transform = self._buffer.lookup_transform(*frames, stamp)
        except ExtrapolationException as error:
            return self.delayed(frames, stamp, error)
        except TransformException as error:
            self._output.unavailable(error)
        else:
            self._output.publish(do_transform_pose_stamped(goal, transform))
        return True

    @override
    def delayed(
        self,
        frames: tuple[str, str],
        stamp: Time,
        error: ExtrapolationException,
    ) -> bool:
        """Discard an old frame and retain one ahead of TF."""
        if self.awaiting(frames, stamp):
            return False
        self._output.unavailable(error)
        return True

    @override
    def awaiting(self, frames: tuple[str, str], stamp: Time) -> bool:
        """Check whether TF has yet to reach the acquisition time."""
        try:
            latest = self._buffer.lookup_transform(*frames, Time())
        except TransformException:
            return False
        return Time.from_msg(latest.header.stamp) < stamp
