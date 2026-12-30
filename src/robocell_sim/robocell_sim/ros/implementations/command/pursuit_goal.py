"""Action responses for the submitted Follow or Search pose."""

from collections.abc import Callable
from dataclasses import dataclass
from typing import Literal, final, override

from robocell_algorithms.interfaces.pursuing import Event

from robocell_sim.ros.interfaces.replies import Replies
from robocell_sim.ros.messages import GoalStatus, PoseStamped

Reply = Event | Literal["fault"]


@final
@dataclass(frozen=True)
class PursuitGoal(Replies):
    """Associate pursuit events with the pose submitted to Nav2."""

    _pose: PoseStamped
    _reply: Callable[[PoseStamped, Reply], None]

    @override
    def accepted(self, watch: Callable[[], None]) -> None:
        self._reply(self._pose, "accepted")
        watch()

    @override
    def rejected(self) -> None:
        self._reply(self._pose, "rejected")

    @override
    def fault(self) -> None:
        self._reply(self._pose, "fault")

    @override
    def refused(self, *, failed: bool) -> None:
        if failed:
            self.fault()
        self._reply(self._pose, "refused")

    @override
    def completed(self, status: int) -> None:
        events: dict[int, Event] = {
            GoalStatus.STATUS_CANCELED: "canceled",
            GoalStatus.STATUS_ABORTED: "aborted",
            GoalStatus.STATUS_SUCCEEDED: "succeeded",
        }
        self._reply(self._pose, events[status])
