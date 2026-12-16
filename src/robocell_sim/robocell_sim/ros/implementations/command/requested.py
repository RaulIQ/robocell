"""One immutable Follow decision with its latest observation."""

from dataclasses import dataclass, replace
from typing import final

from rclpy.time import Time

from robocell_sim.robot.implementations.following.pursuit import Pursuit
from robocell_sim.robot.interfaces.pursuing import Stage
from robocell_sim.ros.messages import PoseStamped


@final
@dataclass(frozen=True)
class Requested:
    """Preserve observation order across target loss and action callbacks."""

    pursuit: Pursuit
    target: tuple[PoseStamped, ...] = ()
    stamp: int = -1
    event: str = "idle"

    def offer(self, pose: PoseStamped, *, search: bool) -> "Requested":
        stamp = Time.from_msg(pose.header.stamp).nanoseconds
        if stamp < self.stamp:
            return self
        if search:
            pursuit = self.pursuit.seek(
                changed=not self.target
                or self.target[0].pose.position != pose.pose.position
            )
            if not pursuit.searching():
                return self
            event = "searching"
        else:
            pursuit = self.pursuit.sight(visible=True)
            event = self.event if pursuit.requested() else "ready"
        return Requested(pursuit, (pose,), stamp, event)

    def lose(self, reason: str) -> "Requested":
        return Requested(self.pursuit.sight(visible=False), (), self.stamp, reason)

    def toggle(self) -> "Requested":
        pursuit = self.pursuit.toggle()
        return replace(
            self,
            pursuit=pursuit,
            event="waiting" if pursuit.requested() else "canceled",
        )

    def goal(self, stage: Stage, event: str) -> "Requested":
        return replace(self, pursuit=self.pursuit.goal(stage), event=event)
