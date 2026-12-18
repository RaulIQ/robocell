"""Action responses for the submitted Follow or Search pose."""

from collections.abc import Callable
from dataclasses import dataclass
from functools import partial
from typing import Protocol, final, override

from rclpy.action.client import ClientGoalHandle
from rclpy.task import Future

from robocell_sim.robot.interfaces.pursuing import Event
from robocell_sim.ros.implementations.command import navigated
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.interfaces.follow_request import Dispatch
from robocell_sim.ros.interfaces.navigation import Endpoint
from robocell_sim.ros.messages import GoalStatus, PoseStamped

Feedback = Callable[[PoseStamped, Event], None]


class _Outcome(Protocol):
    """Correlate a Nav2 response with an accepted goal."""

    def finish(self, future: Future) -> None: ...

    def cancel(self, dispatch: Dispatch) -> None: ...

    def canceled(self, future: Future) -> None: ...


@final
@dataclass(frozen=True, eq=False)
class _Accepted(_Outcome):
    """Discard responses once the client releases this exact goal."""

    _handle: ClientGoalHandle
    _active: Latest[_Outcome]
    _reply: Callable[[Event], None]

    @override
    def finish(self, future: Future) -> None:
        if not self._active.read() or self._active.read()[0] is not self:
            return
        self._active.clear()
        response = future.result()
        status = (
            response.status
            if response is not None
            else GoalStatus.STATUS_UNKNOWN
        )
        events: dict[int, Event] = {
            GoalStatus.STATUS_CANCELED: "canceled",
            GoalStatus.STATUS_ABORTED: "aborted",
            GoalStatus.STATUS_SUCCEEDED: "succeeded",
        }
        self._reply(events.get(status, "finished"))

    @override
    def cancel(self, dispatch: Dispatch) -> None:
        self._handle.cancel_goal_async().add_done_callback(
            dispatch(self.canceled)
        )

    @override
    def canceled(self, future: Future) -> None:
        if self._active.read() and self._active.read()[0] is self:
            response = future.result()
            if response is None or not response.goals_canceling:
                self._reply("refused")


class _Action(Protocol):
    """Submit one goal and correlate its replies on the client's event loop."""

    def ready(self) -> bool: ...

    def send(
        self, pose: PoseStamped, reply: Feedback, *, search: bool
    ) -> None: ...

    def accept(
        self, pose: PoseStamped, reply: Feedback, future: Future
    ) -> None: ...

    def cancel(self) -> None: ...


@final
@dataclass(frozen=True)
class PursuitGoal(_Action):
    """Restrict delayed acceptance to the most recently submitted goal."""

    _endpoint: Endpoint
    _dispatch: Dispatch
    _pending: Latest[Future]
    _active: Latest[_Outcome]

    @override
    def ready(self) -> bool:
        return self._endpoint.server_is_ready()

    @override
    def send(self, pose: PoseStamped, reply: Feedback, *, search: bool) -> None:
        future = self._endpoint.send_goal_async(
            navigated.Goal(pose)("search" if search else "follow")
        )
        self._pending.write(future)
        future.add_done_callback(
            self._dispatch(partial(self.accept, pose, reply))
        )

    @override
    def accept(
        self, pose: PoseStamped, reply: Feedback, future: Future
    ) -> None:
        if not self._pending.read() or self._pending.read()[0] is not future:
            return
        self._pending.clear()
        handle = future.result()
        if handle is None or not handle.accepted:
            reply(pose, "rejected")
            return
        goal = _Accepted(handle, self._active, partial(reply, pose))
        self._active.write(goal)
        reply(pose, "accepted")
        handle.get_result_async().add_done_callback(self._dispatch(goal.finish))

    @override
    def cancel(self) -> None:
        self._active.read()[0].cancel(self._dispatch)
