"""Search and controller topics on the planner's ROS event loop."""

import math
from collections.abc import Callable
from dataclasses import dataclass
from typing import final, override

from rclpy.time import Time

from robocell_sim.robot.interfaces.seeking import Action, View
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.interfaces.follow_request import String
from robocell_sim.ros.interfaces.reporting import Reporting
from robocell_sim.ros.messages import GoalInfo, PoseStamped


@final
@dataclass(frozen=True)
class Reports(Reporting):
    """Translate search decisions into controller and pose messages."""

    _mode: Latest[str]
    _selection: tuple[Callable[[String], None], Callable[[String], None]]
    _status: tuple[Callable[[GoalInfo], None], Callable[[String], None]]
    _search: Callable[[PoseStamped], None]

    @override
    def select(self, name: str) -> None:
        if name != self._mode.read()[0]:
            self._mode.write(name)
            controller = "HomePath" if name == "trail" else "FollowPath"
            self._selection[0](String(data=controller))

    @override
    def __call__(self, frontier: bool) -> None:
        """Report whether a frontier replaced the approach goal."""
        mode = "frontier" if frontier else self._mode.read()[0]
        self._selection[1](String(data=mode))

    @override
    def expire(self, request: bytes, stamp: int) -> None:
        self.select("direct")
        event = GoalInfo(stamp=Time(nanoseconds=stamp).to_msg())
        event.goal_id.uuid = list(request)
        self._status[0](event)
        self._status[1](String(data="search expired"))

    @override
    def publish(self, now: Time, view: View) -> None:
        point, angle, frame = view
        pose = PoseStamped()
        pose.header.stamp = now.to_msg()
        pose.header.frame_id = frame
        pose.pose.position.x, pose.pose.position.y = point
        pose.pose.orientation.z = math.sin(angle / 2)
        pose.pose.orientation.w = math.cos(angle / 2)
        self._search(pose)

    @override
    def notify(self, now: Time, event: Action) -> None:
        """Publish the expiry or viewpoint selected on this tick."""
        if event[0] == "expire":
            self.expire(event[1], event[2])
        elif event[0] == "viewpoint":
            self.publish(now, event[1])
