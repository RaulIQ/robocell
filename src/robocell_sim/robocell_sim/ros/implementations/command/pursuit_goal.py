"""Action responses for the submitted Follow or Search pose."""

import logging
from collections.abc import Callable
from dataclasses import dataclass
from functools import partial
from typing import Literal, Protocol, final, override

from rclpy.action.client import ClientGoalHandle
from rclpy.task import Future

from robocell_sim.robot.interfaces.pursuing import Event
from robocell_sim.ros.implementations.command import navigated
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.interfaces.follow_request import Dispatch
from robocell_sim.ros.interfaces.navigation import Endpoint
from robocell_sim.ros.messages import GoalStatus, PoseStamped

Reply = Event | Literal["fault"]
Feedback = Callable[[PoseStamped, Reply], None]


class _Outcome(Protocol):
    """Correlate a Nav2 response with an accepted goal."""

    def watch(
        self, dispatch: Dispatch, pending: Latest[Future], *, retry: bool
    ) -> None: ...

    def finish(
        self,
        dispatch: Dispatch,
        pending: Latest[Future],
        future: Future,
        *,
        retry: bool,
    ) -> None: ...

    def complete(self, event: Event) -> None: ...

    def cancel(self, dispatch: Dispatch) -> None: ...

    def canceled(self, future: Future) -> None: ...


@final
@dataclass(frozen=True, eq=False)
class _Accepted(_Outcome):
    """Discard responses once the client releases this exact goal."""

    _handle: ClientGoalHandle
    _active: Latest[_Outcome]
    _reply: Callable[[Reply], None]
    _attempt: Latest[Future]

    @override
    def watch(
        self, dispatch: Dispatch, pending: Latest[Future], *, retry: bool
    ) -> None:
        future = self._handle.get_result_async()
        pending.write(future)
        future.add_done_callback(
            dispatch(partial(self.finish, dispatch, pending, retry=retry))
        )

    @override
    def finish(
        self,
        dispatch: Dispatch,
        pending: Latest[Future],
        future: Future,
        *,
        retry: bool,
    ) -> None:
        if pending.read() != (future,):
            return
        pending.clear()
        events: dict[int, Event] = {
            GoalStatus.STATUS_CANCELED: "canceled",
            GoalStatus.STATUS_ABORTED: "aborted",
            GoalStatus.STATUS_SUCCEEDED: "succeeded",
        }
        if (
            (error := future.exception()) is not None
            or (response := future.result()) is None
            or response.status not in events
        ):
            logging.getLogger().error(
                "Nav2 follow result failed: %s",
                error or "unknown status",
            )
            self._reply("fault")
            if retry:
                self.watch(dispatch, pending, retry=False)
        else:
            self.complete(events[response.status])

    @override
    def complete(self, event: Event) -> None:
        self._active.clear()
        self._attempt.clear()
        self._reply(event)

    @override
    def cancel(self, dispatch: Dispatch) -> None:
        future = self._handle.cancel_goal_async()
        self._attempt.write(future)
        future.add_done_callback(dispatch(self.canceled))

    @override
    def canceled(self, future: Future) -> None:
        if self._attempt.read() != (future,):
            return
        self._attempt.clear()
        if (error := future.exception()) is not None or (
            response := future.result()
        ) is None:
            logging.getLogger().error(
                "Nav2 follow cancellation failed: %s",
                error or "missing response",
            )
            self._reply("fault")
            self._reply("refused")
        elif not response.goals_canceling:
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

    def track(
        self, handle: ClientGoalHandle, reply: Callable[[Reply], None]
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
        if self._pending.read() != (future,):
            return
        self._pending.clear()
        if (error := future.exception()) is not None or (
            handle := future.result()
        ) is None:
            logging.getLogger().error(
                "Nav2 follow acceptance failed: %s", error or "missing handle"
            )
            reply(pose, "fault")
        elif handle.accepted:
            self.track(handle, partial(reply, pose))
        else:
            reply(pose, "rejected")

    @override
    def track(
        self, handle: ClientGoalHandle, reply: Callable[[Reply], None]
    ) -> None:
        goal = _Accepted(handle, self._active, reply, Latest())
        self._active.write(goal)
        reply("accepted")
        goal.watch(self._dispatch, self._pending, retry=True)

    @override
    def cancel(self) -> None:
        self._active.read()[0].cancel(self._dispatch)
