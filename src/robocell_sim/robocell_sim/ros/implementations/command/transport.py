"""One Nav2 action lifecycle for Home, Follow and Search."""

import logging
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from functools import partial
from typing import Literal, Protocol, final, override

from rclpy.action.client import ClientGoalHandle
from rclpy.task import Future

from robocell_sim.ros.implementations.command.navigated import Goal
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.interfaces.action import Action, Mode
from robocell_sim.ros.interfaces.dispatch import Dispatch
from robocell_sim.ros.interfaces.navigation import Endpoint
from robocell_sim.ros.interfaces.replies import Replies
from robocell_sim.ros.messages import GoalStatus, PoseStamped

Role = Literal["acceptance", "result", "cancellation"]
Response = Callable[[Future], None]


class _Submission(Action, Protocol):
    """Observe responses for either action on the shared motion slot."""

    def submit(self, future: Future, mode: str, replies: Replies) -> None: ...


@final
@dataclass(frozen=True)
class Transport(_Submission):
    """Keep cancellation bound to the currently accepted Nav2 handle."""

    _endpoint: Endpoint
    _dispatch: Dispatch
    _cancel: Latest[Callable[[], None]] = field(default_factory=Latest)

    @override
    def ready(self) -> bool:
        return self._endpoint.server_is_ready()

    @override
    def send(self, pose: PoseStamped, mode: Mode, replies: Replies) -> None:
        self.submit(
            self._endpoint.send_goal_async(Goal(pose)(mode)),
            "home" if mode == "home" else "follow",
            replies,
        )

    @override
    def submit(self, future: Future, mode: str, replies: Replies) -> None:
        """Bind a submitted action to the same cancellation lifecycle."""
        pending = _Pending(
            self._dispatch,
            self._cancel,
            {
                "acceptance": Latest(),
                "result": Latest(),
                "cancellation": Latest(),
            },
        )
        pending.expect(
            "acceptance",
            future,
            _Request(mode, replies, pending).accept,
        )

    @override
    def cancel(self) -> None:
        self._cancel.read()[0]()


class _Responses(Protocol):
    """Match each delivered response to its original request."""

    def expect(self, role: Role, future: Future, receive: Response) -> None: ...
    def deliver(
        self,
        role: Role,
        receive: Response,
        future: Future,
    ) -> None: ...
    def retain(self, cancel: Callable[[], None]) -> None: ...
    def clear(self) -> None: ...


@final
@dataclass(frozen=True)
class _Pending(_Responses):
    """Retain only responses belonging to the current goal and attempt."""

    _dispatch: Dispatch
    _cancel: Latest[Callable[[], None]]
    _pending: Mapping[Role, Latest[Future]]

    @override
    def expect(self, role: Role, future: Future, receive: Response) -> None:
        self._pending[role].write(future)
        future.add_done_callback(
            self._dispatch(partial(self.deliver, role, receive)),
        )

    @override
    def deliver(self, role: Role, receive: Response, future: Future) -> None:
        if (expected := self._pending[role].read()) and expected[0] is future:
            self._pending[role].clear()
            receive(future)

    @override
    def retain(self, cancel: Callable[[], None]) -> None:
        self._cancel.write(cancel)

    @override
    def clear(self) -> None:
        self._cancel.clear()
        for response in self._pending.values():
            response.clear()


class _Lifecycle(Protocol):
    """Correlate the accepted handle, result and cancellation attempts."""

    def accept(self, future: Future) -> None: ...
    def watch(self, handle: ClientGoalHandle, *, retry: bool) -> None: ...
    def finish(
        self,
        handle: ClientGoalHandle,
        future: Future,
        *,
        retry: bool,
    ) -> None: ...
    def cancel(self, handle: ClientGoalHandle) -> None: ...
    def canceled(self, future: Future) -> None: ...


@final
@dataclass(frozen=True)
class _Request(_Lifecycle):
    """Retain ownership until rejection or a confirmed terminal result."""

    _mode: str
    _replies: Replies
    _pending: _Responses

    @override
    def accept(self, future: Future) -> None:
        if (error := future.exception()) is not None or (
            handle := future.result()
        ) is None:
            logging.getLogger().error(
                "Nav2 %s acceptance failed: %s",
                self._mode,
                error or "missing handle",
            )
            self._replies.fault()
        elif not handle.accepted:
            self._replies.rejected()
        else:
            self._pending.retain(partial(self.cancel, handle))
            self._replies.accepted(partial(self.watch, handle, retry=True))

    @override
    def watch(self, handle: ClientGoalHandle, *, retry: bool) -> None:
        self._pending.expect(
            "result",
            handle.get_result_async(),
            partial(self.finish, handle, retry=retry),
        )

    @override
    def finish(
        self,
        handle: ClientGoalHandle,
        future: Future,
        *,
        retry: bool,
    ) -> None:
        if (
            (error := future.exception()) is not None
            or (response := future.result()) is None
            or response.status
            not in {
                GoalStatus.STATUS_CANCELED,
                GoalStatus.STATUS_ABORTED,
                GoalStatus.STATUS_SUCCEEDED,
            }
        ):
            logging.getLogger().error(
                "Nav2 %s result failed: %s",
                self._mode,
                error or "unknown status",
            )
            self._replies.fault()
            if retry:
                self.watch(handle, retry=False)
        else:
            self._pending.clear()
            self._replies.completed(response.status)

    @override
    def cancel(self, handle: ClientGoalHandle) -> None:
        self._pending.expect(
            "cancellation",
            handle.cancel_goal_async(),
            self.canceled,
        )

    @override
    def canceled(self, future: Future) -> None:
        if (error := future.exception()) is not None or (
            response := future.result()
        ) is None:
            logging.getLogger().error(
                "Nav2 %s cancellation failed: %s",
                self._mode,
                error or "missing response",
            )
            self._replies.refused(failed=True)
        elif not response.goals_canceling:
            self._replies.refused(failed=False)
