"""Shared Nav2 ownership for interactive and headless clients."""

import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from functools import partial
from typing import Literal, Protocol, final, override

from nav2_msgs.action import NavigateToPose
from rclpy.action.client import ActionClient, ClientGoalHandle
from rclpy.duration import Duration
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
from robocell_sim.ros.implementations.command.follow import follow
from robocell_sim.ros.implementations.command.trace import Trace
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

__all__ = [
    "Commands",
    "Controls",
    "Trace",
    "client",
    "inhibit",
    "navigation",
    "shutdown",
]


def inhibit(node: Node) -> Publisher:
    """Connect to the mux lock before navigation starts."""
    return node.create_publisher(Bool, "/navigation/inhibit", 1)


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
    _pending: dict[Role, Future]

    @override
    def expect(self, role: Role, future: Future, receive: Response) -> None:
        self._pending[role] = future
        future.add_done_callback(
            self._dispatch(partial(self.deliver, role, receive))
        )

    @override
    def deliver(self, role: Role, receive: Response, future: Future) -> None:
        if self._pending.get(role) is future:
            del self._pending[role]
            receive(future)

    @override
    def clear(self) -> None:
        self._pending.clear()


class _Action(Protocol):
    """Dispatch one Home action and receive its asynchronous responses."""

    def send(self, trip: _Journey, pose: PoseStamped) -> None: ...
    def accept(self, trip: _Journey, future: Future) -> None: ...
    def finish(self, trip: _Journey, future: Future) -> None: ...
    def cancel(self, trip: _Journey) -> None: ...
    def canceled(self, trip: _Journey, future: Future) -> None: ...


@final
@dataclass(frozen=True)
class _Goal(_Action):
    """Own the Nav2 resources for one Home goal until it terminates."""

    _action: Endpoint
    _trace: Trace
    _pending: _Responses
    _handle: deque[ClientGoalHandle]

    @override
    def send(self, trip: _Journey, pose: PoseStamped) -> None:
        trip.goal("sent", "returning")
        self._trace.sent(pose)
        self._pending.expect(
            "acceptance",
            self._action.send_goal_async(homed.goal(pose)),
            partial(self.accept, trip),
        )

    @override
    def accept(self, trip: _Journey, future: Future) -> None:
        goal = future.result()
        if goal is None or not goal.accepted:
            trip.goal("rejected", "rejected")
            self._trace.rejected()
        else:
            trip.goal("accepted", "returning")
            self._handle.append(goal)
            self._pending.expect(
                "result", goal.get_result_async(), partial(self.finish, trip)
            )
        trip.change("refresh")

    @override
    def finish(self, trip: _Journey, future: Future) -> None:
        self._pending.clear()
        self._handle.clear()
        response = future.result()
        status = (
            response.status
            if response is not None
            else GoalStatus.STATUS_UNKNOWN
        )
        success = status == GoalStatus.STATUS_SUCCEEDED
        trip.goal(
            "succeeded" if success else "finished",
            {
                GoalStatus.STATUS_SUCCEEDED: "reached",
                GoalStatus.STATUS_CANCELED: "canceled",
            }.get(status, "ended"),
        )
        self._trace.completed(status)
        trip.change("refresh")

    @override
    def cancel(self, trip: _Journey) -> None:
        self._pending.expect(
            "cancellation",
            self._handle[0].cancel_goal_async(),
            partial(self.canceled, trip),
        )

    @override
    def canceled(self, trip: _Journey, future: Future) -> None:
        response = future.result()
        if response is None or not response.goals_canceling:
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

    _origin: deque[Home]
    _ready: Callable[[], bool]
    _stop: Callable[[], None]
    _goal: _Action

    @override
    def observe(self) -> None:
        if self._origin:
            self._origin[0].observe()

    @override
    def available(self) -> bool:
        return bool(self._origin) and self._origin[0].available()

    @override
    def apply(self, decision: Decision, trip: _Journey) -> None:
        if decision in {"stop", "hold", "cancel"}:
            self._stop()
        if decision == "cancel":
            self._goal.cancel(trip)
        elif decision == "start" and self._origin:
            self.start(trip)

    @override
    def start(self, trip: _Journey) -> None:
        if self._ready():
            self._origin[0].home()
        else:
            trip.goal("stop", "unavailable")


@final
@dataclass(frozen=True)
class _Route(_Journey):
    """Deliver operator, action and localization events to the current trip."""

    _trip: deque[Coordinating]
    _follow: FollowRequest
    _clock: Clock
    _motion: _Motion

    @override
    def available(self) -> bool:
        return self._motion.available()

    @override
    def status(self) -> HomeStatus:
        return self._trip[0].status()

    @override
    def goal(self, event: Event, label: str) -> None:
        self._trip.append(self._trip[0].goal(event, label))

    @override
    def change(self, event: Change) -> None:
        self._motion.observe()
        trip, decision = self._trip[0].change(
            event,
            fresh=self._motion.available(),
            released=self._follow.status().pursuit.released(),
            now=self._clock.now(),
        )
        self._trip.append(trip)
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
class Commands(Navigation):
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
    def released(self) -> bool:
        home, _ = self._trip.status()
        return not home.busy() and self._follow.status().pursuit.released()

    @override
    def status(self) -> Status:
        follow = self._follow.status()
        home, event = self._trip.status()
        return Status(follow.pursuit, follow.event, home, event)


def shutdown(
    commands: Navigation, dispatch: Callable[[], None], lock: Publisher
) -> None:
    """Hold Stop until release or leave Nav2 locked at the surviving mux."""
    commands.stop()
    deadline = time.monotonic() + 1.0
    while not commands.released() and time.monotonic() < deadline:
        dispatch()
        commands.update()
        time.sleep(0.01)
    if not commands.released():
        lock.publish(Bool(data=True))
        lock.wait_for_all_acked(Duration(seconds=0.1))


def client(node: Node) -> ActionClient:
    """Connect to the autonomous navigation endpoint."""
    return ActionClient(node, NavigateToPose, "/navigate_to_pose")


def navigation(
    node: Node,
    action: Endpoint,
    controls: Controls,
    mapping: Buffer | None = None,
) -> Navigation:
    """Keep the Home trip local to the same event loop as the pursuit."""
    pursuit = follow(node, action, controls.stop, controls.dispatch)
    clock = Timed(node)
    goal = _Goal(
        action, controls.trace, _Pending(controls.dispatch, {}), deque(maxlen=1)
    )
    origin: deque[Home] = deque(maxlen=1)
    trip = _Route(
        deque([Trip(Return())], maxlen=1),
        pursuit,
        clock,
        _Drive(origin, action.server_is_ready, controls.stop, goal),
    )
    if mapping is not None:
        origin.append(
            homed.Homed(
                mapping,
                partial(goal.send, trip),
                [],
                Recent(clock, homed.HOME_MAP_TIMEOUT, homed.HOME_MAP_SKEW),
            )
        )
        node.create_subscription(
            String,
            "/localization/recovery",
            controls.dispatch(trip.recover),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        trip.change("refresh")
    return Commands(pursuit, trip)
