"""Join filtered odometry and the current rolling costmap for a turn."""

from dataclasses import dataclass, field
from math import atan2, isfinite
from typing import Protocol, final, override

from rclpy.time import Time

from robocell_sim.robot.implementations.detection.recent import (
    GOAL_LIMIT,
    OBSERVATION,
)
from robocell_sim.robot.implementations.following.revolution import Revolution
from robocell_sim.robot.implementations.following.sweep import Sweep
from robocell_sim.robot.interfaces.searching import Point
from robocell_sim.ros.implementations.command.current import Current
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.messages import OccupancyGrid, Odometry


class _Measurements(Protocol):
    """Measure the scan in the odom frame shared by the rolling grid."""

    def sample(self, message: Odometry) -> None: ...
    def finish(self, stamp: int) -> None: ...
    def begin(self) -> None: ...
    def clear(self, now: int) -> bool: ...
    def progress(self) -> Revolution: ...


@final
@dataclass(frozen=True)
class Bearing(_Measurements):
    """Retain the latest physical yaw and the scan's accumulated angle."""

    _grid: Latest[OccupancyGrid]
    _pose: Current[tuple[int, float, Point]] = field(
        default_factory=lambda: Current((-1, 0.0, (0.0, 0.0)))
    )
    _end: Latest[int] = field(default_factory=Latest)
    _arc: Current[Revolution] = field(
        default_factory=lambda: Current(Revolution(-1, 0.0))
    )

    @override
    def sample(self, message: Odometry) -> None:
        """Reject regressions and invalid planar odometry."""
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        q = message.pose.pose.orientation
        p = message.pose.pose.position
        if (
            stamp > self._pose.read()[0]
            and message.header.frame_id == "odom"
            and all(map(isfinite, (p.x, p.y, q.z, q.w)))
            and (q.z or q.w)
        ):
            yaw = 2 * atan2(q.z, q.w)
            self._pose.record((stamp, yaw, (p.x, p.y)))
            if not self._end.read() or stamp <= self._end.read()[0]:
                self._arc.record(self.progress().advance(stamp, yaw))

    @override
    def finish(self, stamp: int) -> None:
        """Wait only for headings measured by the terminal result."""
        self._end.write(stamp)

    @override
    def begin(self) -> None:
        """Anchor the turn to the last heading before dispatch."""
        stamp, yaw, _ = self._pose.read()
        self._arc.record(Revolution(stamp, yaw))
        self._end.clear()

    @override
    def progress(self) -> Revolution:
        """Observe the scan using physical headings."""
        return self._arc.read()

    @override
    def clear(self, now: int) -> bool:
        """Require fresh aligned odometry and the rolling costmap."""
        stamp, _, point = self._pose.read()
        return (
            stamp >= 0
            and bool(self._grid.read())
            and _Local(self._grid.read()[0])(point, now)
        )


@final
@dataclass(frozen=True)
class _Local:
    """Translate the filtered position into the axis-aligned odom grid."""

    _grid: OccupancyGrid

    def __call__(self, point: Point, now: int) -> bool:
        info = self._grid.info
        q = info.origin.orientation
        p = info.origin.position
        robot = point[0] - p.x, point[1] - p.y
        stamp = Time.from_msg(self._grid.header.stamp).nanoseconds
        return (
            self._grid.header.frame_id == "odom"
            and OBSERVATION.start <= now - stamp <= GOAL_LIMIT
            and (q.x, q.y, q.z, abs(q.w)) == (0.0, 0.0, 0.0, 1.0)
            and info.width * info.height == len(self._grid.data)
            and all(map(isfinite, robot))
            and Sweep(self._grid.data, info.width, info.resolution)(robot)
        )
