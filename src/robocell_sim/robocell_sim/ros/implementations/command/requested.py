"""One immutable Follow decision with its latest observation."""

from dataclasses import dataclass, replace
from typing import Protocol, final, override

from rclpy.time import Time

from robocell_sim.robot.interfaces.pursuing import Outcome, Pursuing
from robocell_sim.ros.interfaces.following import Following, Snapshot
from robocell_sim.ros.messages import PoseStamped


class _Request(Following, Protocol):
    """Preserve target observations across operator and Nav2 updates."""

    def offer(self, pose: PoseStamped, *, search: bool) -> "Requested": ...
    def lose(self, reason: str) -> "Requested": ...
    def toggle(self) -> "Requested": ...
    def goal(self, outcome: Outcome) -> "Requested": ...


@final
@dataclass(frozen=True)
class Requested(_Request):
    """Preserve observation order across target loss and action callbacks."""

    _pursuit: Pursuing
    _target: tuple[PoseStamped, ...] = ()
    _stamp: int = -1
    _event: str = "idle"

    @override
    def snapshot(self) -> Snapshot:
        """Capture pursuit, event and observation at the same instant."""
        return self._pursuit, self._event, self._target, self._stamp

    @override
    def offer(self, pose: PoseStamped, *, search: bool) -> "Requested":
        """Ignore obsolete observations and unsolicited viewpoints."""
        stamp = Time.from_msg(pose.header.stamp).nanoseconds
        if stamp < self._stamp:
            return self
        if search:
            pursuit = self._pursuit.seek(
                changed=not self._target
                or self._target[0].pose.position != pose.pose.position
            )
            event = "searching"
        else:
            pursuit = self._pursuit.sight(visible=True)
            event = self._event if pursuit.status().requested() else "ready"
        return (
            self
            if search and not pursuit.status().searching()
            else Requested(pursuit, (pose,), stamp, event)
        )

    @override
    def lose(self, reason: str) -> "Requested":
        """Preserve the observation deadline after losing sight."""
        return Requested(
            self._pursuit.sight(visible=False), (), self._stamp, reason
        )

    @override
    def toggle(self) -> "Requested":
        """Apply an operator request without losing the last observation."""
        pursuit = self._pursuit.toggle()
        return replace(
            self,
            _pursuit=pursuit,
            _event="waiting" if pursuit.status().requested() else "canceled",
        )

    @override
    def goal(self, outcome: Outcome) -> "Requested":
        """Apply a Nav2 reply without refreshing the target."""
        pursuit, event, _ = outcome
        return replace(self, _pursuit=pursuit, _event=event)
