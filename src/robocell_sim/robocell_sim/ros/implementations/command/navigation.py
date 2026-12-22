"""Shared Nav2 ownership for interactive and headless clients."""

import logging
from collections.abc import Callable, Mapping
from concurrent.futures import Future as Destination
from dataclasses import dataclass
from functools import partial
from typing import Literal, Protocol, final, override

from nav2_msgs.action import NavigateToPose
from rclpy.action.client import ActionClient, ClientGoalHandle
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future

from robocell_sim.robot.implementations.detection.recent import Recent
from robocell_sim.robot.implementations.following.returning import Return
from robocell_sim.robot.implementations.following.trip import Trip
from robocell_sim.robot.interfaces.clock import Clock
from robocell_sim.robot.interfaces.coordinating import (
    Change,
    Coordinating,
    Decision,
)
from robocell_sim.robot.interfaces.coordinating import Status as HomeStatus
from robocell_sim.robot.interfaces.returning import Event
from robocell_sim.ros.implementations.clock.timed import Timed
from robocell_sim.ros.implementations.command import homed
from robocell_sim.ros.implementations.command.controls import Controls
from robocell_sim.ros.implementations.command.follow import Follow
from robocell_sim.ros.implementations.command.navigated import Goal
from robocell_sim.ros.implementations.command.shutdown import Shutdown
from robocell_sim.ros.implementations.command.trace import Trace
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.interfaces.follow_request import (
    Dispatch,
    FollowRequest,
    String,
)
from robocell_sim.ros.interfaces.home import Home
from robocell_sim.ros.interfaces.navigation import (
    Endpoint,
    Mode,
    Navigation,
    Status,
)
from robocell_sim.ros.messages import Bool, Buffer, GoalStatus, PoseStamped

__all__ = ["Controls", "Nav2", "Shutdown", "Trace"]


class _Journey(Protocol):
    """Apply Home events to the trip on the client's event loop."""

    def change(self, event: Change) -> None: ...
    def goal(self, event: Event, label: str) -> None: ...
    def recover(self, status: String) -> None: ...
    def status(self) -> HomeStatus: ...
    def available(self) -> bool: ...


Role = Literal["acceptance", "result", "cancellation"]
Response = Callable[[Future], None]


class _Responses(Protocol):
    """Match each delivered response to its original request."""

    def expect(self, role: Role, future: Future, receive: Response) -> None: ...
    def deliver(
        self, role: Role, receive: Response, future: Future
    ) -> None: ...
    def clear(self) -> None: ...


@final
@dataclass(frozen=True)
class _Pending(_Responses):
    """Retain only responses belonging to the current goal and attempt."""

    _dispatch: Dispatch
    _pending: Mapping[Role, Latest[Future]]

    @override
    def expect(self, role: Role, future: Future, receive: Response) -> None:
        self._pending[role].write(future)
        future.add_done_callback(
            self._dispatch(partial(self.deliver, role, receive))
        )

    @override
    def deliver(self, role: Role, receive: Response, future: Future) -> None:
        if self._pending[role].read() == (future,):
            self._pending[role].clear()
            receive(future)

    @override
    def clear(self) -> None:
        for response in self._pending.values():
            response.clear()


class _Result(Protocol):
    """Distinguish terminal responses from a lost result."""

    def watch(self, *, retry: bool) -> None: ...
    def finish(self, future: Future, *, retry: bool) -> None: ...
    def complete(self, status: int) -> None: ...


@final
@dataclass(frozen=True)
class _Confirmation(_Result):
    """Keep the Home handle available until Nav2 confirms termination."""

    _trip: _Journey
    _pending: _Responses
    _handle: Latest[ClientGoalHandle]
    _trace: Trace

    @override
    def watch(self, *, retry: bool) -> None:
        self._pending.expect(
            "result",
            self._handle.read()[0].get_result_async(),
            partial(self.finish, retry=retry),
        )

    @override
    def finish(self, future: Future, *, retry: bool) -> None:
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
                "Nav2 home result failed: %s",
                error or "unknown status",
            )
            self._trip.goal("stop", "canceling")
            self._trip.change("refresh")
            if retry:
                self.watch(retry=False)
        else:
            self.complete(response.status)

    @override
    def complete(self, status: int) -> None:
        self._pending.clear()
        self._handle.clear()
        success = status == GoalStatus.STATUS_SUCCEEDED
        self._trip.goal(
            "succeeded" if success else "finished",
            {
                GoalStatus.STATUS_SUCCEEDED: "reached",
                GoalStatus.STATUS_CANCELED: "canceled",
            }.get(status, "ended"),
        )
        self._trace.completed(status)
        self._trip.change("refresh")


class _Action(Protocol):
    """Dispatch one Home action and receive its asynchronous responses."""

    def send(self, trip: _Journey, pose: PoseStamped) -> None: ...
    def accept(self, trip: _Journey, future: Future) -> None: ...
    def watch(self, trip: _Journey, goal: ClientGoalHandle) -> None: ...
    def cancel(self, trip: _Journey) -> None: ...
    def canceled(self, trip: _Journey, future: Future) -> None: ...


@final
@dataclass(frozen=True)
class _Goal(_Action):
    """Own the Nav2 resources for one Home goal until it terminates."""

    _action: Endpoint
    _trace: Trace
    _pending: _Responses
    _handle: Latest[ClientGoalHandle]

    @override
    def send(self, trip: _Journey, pose: PoseStamped) -> None:
        trip.goal("sent", "returning")
        self._trace.sent(pose)
        self._pending.expect(
            "acceptance",
            self._action.send_goal_async(Goal(pose)("home")),
            partial(self.accept, trip),
        )

    @override
    def accept(self, trip: _Journey, future: Future) -> None:
        if (error := future.exception()) is not None or (
            goal := future.result()
        ) is None:
            logging.getLogger().error(
                "Nav2 home acceptance failed: %s",
                error or "missing handle",
            )
            trip.goal("stop", "canceling")
        elif not goal.accepted:
            trip.goal("rejected", "rejected")
            self._trace.rejected()
        else:
            trip.goal("accepted", "returning")
            self.watch(trip, goal)
        trip.change("refresh")

    @override
    def watch(self, trip: _Journey, goal: ClientGoalHandle) -> None:
        self._handle.write(goal)
        _Confirmation(trip, self._pending, self._handle, self._trace).watch(
            retry=True
        )

    @override
    def cancel(self, trip: _Journey) -> None:
        self._pending.expect(
            "cancellation",
            self._handle.read()[0].cancel_goal_async(),
            partial(self.canceled, trip),
        )

    @override
    def canceled(self, trip: _Journey, future: Future) -> None:
        if (error := future.exception()) is not None or (
            response := future.result()
        ) is None:
            logging.getLogger().error(
                "Nav2 home cancellation failed: %s",
                error or "missing response",
            )
        elif response.goals_canceling:
            return
        trip.goal("refused", "refused")


class _Motion(Protocol):
    """Execute the trip's motion decisions against the original map pose."""

    def observe(self) -> None: ...
    def available(self) -> bool: ...
    def apply(self, decision: Decision, trip: _Journey) -> None: ...
    def start(self, trip: _Journey) -> None: ...


@final
@dataclass(frozen=True)
class _Drive(_Motion):
    """Hold manual priority and dispatch Home only while Nav2 is ready."""

    _origin: Latest[Home]
    _ready: Callable[[], bool]
    _stop: Callable[[], None]
    _goal: _Action

    @override
    def observe(self) -> None:
        if self._origin.read():
            self._origin.read()[0].observe()

    @override
    def available(self) -> bool:
        return bool(self._origin.read()) and self._origin.read()[0].available()

    @override
    def apply(self, decision: Decision, trip: _Journey) -> None:
        if decision in {"stop", "hold", "cancel"}:
            self._stop()
        if decision == "cancel":
            self._goal.cancel(trip)
        elif decision == "start" and self._origin.read():
            self.start(trip)

    @override
    def start(self, trip: _Journey) -> None:
        if self._ready():
            self._origin.read()[0].home()
        else:
            trip.goal("stop", "unavailable")


@final
@dataclass(frozen=True)
class _Route(_Journey):
    """Deliver operator, action and localization events to the current trip."""

    _trip: Latest[Coordinating]
    _follow: FollowRequest
    _clock: Clock
    _motion: _Motion

    @override
    def available(self) -> bool:
        return self._motion.available()

    @override
    def status(self) -> HomeStatus:
        return self._trip.read()[0].status()

    @override
    def goal(self, event: Event, label: str) -> None:
        self._trip.write(self._trip.read()[0].goal(event, label))

    @override
    def change(self, event: Change) -> None:
        self._motion.observe()
        trip, decision = self._trip.read()[0].change(
            event,
            fresh=self._motion.available(),
            released=self._follow.status().snapshot()[0].status().released(),
            now=self._clock.now(),
        )
        self._trip.write(trip)
        self._motion.apply(decision, self)
        if decision == "follow":
            self._follow.toggle()
        elif decision == "stop":
            self._follow.stop()
            self.change("refresh")

    @override
    def recover(self, status: String) -> None:
        if status.data == "ready":
            self.change("ready")
        elif status.data == "recovering":
            self.change("recovering")
        else:
            self.change("failed")


@final
@dataclass(frozen=True)
class _Commands(Navigation):
    """Serialize operator requests with asynchronous navigation results."""

    _follow: FollowRequest
    _trip: _Journey

    @override
    def toggle(self, mode: Mode) -> None:
        self._trip.change(mode)

    @override
    def stop(self) -> None:
        self._trip.change("stop")

    @override
    def update(self) -> None:
        self._follow.update()
        self._trip.change("refresh")

    @override
    def available(self) -> bool:
        home, _ = self._trip.status()
        return home.available() and self._trip.available()

    @override
    def status(self) -> Status:
        pursuit, target, _, _ = self._follow.status().snapshot()
        home, event = self._trip.status()
        return Status(pursuit.status(), target, home, event)


class _Connection(Protocol):
    """Connect ROS endpoints to one navigation event loop."""

    def inhibit(self) -> Publisher: ...
    def connect(
        self,
        trip: _Journey,
        origin: Latest[Home],
        destination: tuple[_Action, Buffer],
        dispatch: Dispatch,
    ) -> None: ...
    def client(self) -> ActionClient: ...
    def navigation(
        self,
        action: Endpoint,
        controls: Controls,
        mapping: tuple[Buffer, ...] = (),
    ) -> Navigation: ...


@final
@dataclass(frozen=True)
class Nav2(_Connection):
    """Build the navigation endpoints owned by a ROS node."""

    _node: Node

    @override
    def inhibit(self) -> Publisher:
        """Connect to the mux lock before navigation starts."""
        return self._node.create_publisher(Bool, "/navigation/inhibit", 1)

    @override
    def client(self) -> ActionClient:
        """Connect to the autonomous navigation endpoint."""
        return ActionClient(self._node, NavigateToPose, "/navigate_to_pose")

    @override
    def navigation(
        self,
        action: Endpoint,
        controls: Controls,
        mapping: tuple[Buffer, ...] = (),
    ) -> Navigation:
        """Keep the Home trip local to the same event loop as the pursuit."""
        stop, dispatch, trace = controls.ports()
        pursuit = Follow(self._node, action)(stop, dispatch)
        clock = Timed(self._node)
        goal = _Goal(
            action,
            trace,
            _Pending(
                dispatch,
                {
                    "acceptance": Latest(),
                    "result": Latest(),
                    "cancellation": Latest(),
                },
            ),
            Latest(),
        )
        origin: Latest[Home] = Latest()
        trip = _Route(
            Latest[Coordinating]((Trip(Return()),)),
            pursuit,
            clock,
            _Drive(origin, action.server_is_ready, stop, goal),
        )
        if mapping:
            self.connect(trip, origin, (goal, mapping[0]), dispatch)
        return _Commands(pursuit, trip)

    @override
    def connect(
        self,
        trip: _Journey,
        origin: Latest[Home],
        destination: tuple[_Action, Buffer],
        dispatch: Dispatch,
    ) -> None:
        """Bind Home to the same event loop when a map is available."""
        goal, buffer = destination
        origin.write(
            homed.Homed(
                buffer,
                partial(goal.send, trip),
                Destination(),
                Recent(
                    Timed(self._node),
                    homed.HOME_MAP_TIMEOUT,
                    homed.HOME_MAP_SKEW,
                ),
            )
        )
        self._node.create_subscription(
            String,
            "/localization/recovery",
            dispatch(trip.recover),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        trip.change("refresh")
