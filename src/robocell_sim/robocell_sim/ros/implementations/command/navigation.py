"""Shared Nav2 ownership for interactive and headless clients."""

from collections.abc import Callable
from concurrent.futures import Future as Destination
from dataclasses import dataclass
from functools import partial
from typing import Protocol, final, override

from nav2_msgs.action import NavigateToPose
from rclpy.action.client import ActionClient
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.qos import DurabilityPolicy, QoSProfile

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
from robocell_sim.ros.implementations.command.current import Current
from robocell_sim.ros.implementations.command.follow import Follow
from robocell_sim.ros.implementations.command.shutdown import Shutdown
from robocell_sim.ros.implementations.command.trace import Trace
from robocell_sim.ros.implementations.command.transport import Transport
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.interfaces.action import Action
from robocell_sim.ros.interfaces.follow_request import (
    FollowRequest,
    String,
)
from robocell_sim.ros.interfaces.home import Home
from robocell_sim.ros.interfaces.inputs import Inputs
from robocell_sim.ros.interfaces.measurements import Measurements
from robocell_sim.ros.interfaces.navigation import (
    Endpoint,
    Mode,
    Navigation,
    Status,
)
from robocell_sim.ros.interfaces.replies import Replies
from robocell_sim.ros.interfaces.rotation import Rotation
from robocell_sim.ros.messages import Bool, Buffer, GoalStatus, PoseStamped

__all__ = ["Controls", "Nav2", "Shutdown", "Trace"]


_SILENT = Trace()


class _Journey(Protocol):
    """Apply Home events to the trip on the client's event loop."""

    def change(self, event: Change) -> None: ...
    def goal(self, event: Event, label: str) -> None: ...
    def recover(self, status: String) -> None: ...
    def status(self) -> HomeStatus: ...
    def available(self) -> bool: ...


@final
@dataclass(frozen=True)
class _Home(Replies):
    """Apply action replies to the trip and its measurements."""

    _trip: _Journey
    _trace: Measurements

    @override
    def accepted(self, watch: Callable[[], None]) -> None:
        self._trip.goal("accepted", "returning")
        watch()
        self._trip.change("refresh")

    @override
    def rejected(self) -> None:
        self._trip.goal("rejected", "rejected")
        self._trace.rejected()
        self._trip.change("refresh")

    @override
    def fault(self) -> None:
        self._trip.goal("stop", "canceling")
        self._trip.change("refresh")

    @override
    def refused(self, *, failed: bool) -> None:
        self._trip.goal("refused", "refused")

    @override
    def completed(self, status: int) -> None:
        self._trip.goal(
            "succeeded"
            if status == GoalStatus.STATUS_SUCCEEDED
            else "finished",
            {
                GoalStatus.STATUS_SUCCEEDED: "reached",
                GoalStatus.STATUS_CANCELED: "canceled",
            }.get(status, "ended"),
        )
        self._trace.completed(status)
        self._trip.change("refresh")


class _Motion(Protocol):
    """Execute the trip's motion decisions against the original map pose."""

    def observe(self) -> None: ...
    def available(self) -> bool: ...
    def apply(self, decision: Decision, trip: _Journey) -> None: ...
    def start(self, trip: _Journey) -> None: ...
    def send(self, trip: _Journey, pose: PoseStamped) -> None: ...


@final
@dataclass(frozen=True)
class _Drive(_Motion):
    """Hold manual priority and dispatch Home only while Nav2 is ready."""

    _origin: Latest[Home]
    _stop: Callable[[], None]
    _goal: Action
    _trace: Measurements

    @override
    def send(self, trip: _Journey, pose: PoseStamped) -> None:
        trip.goal("sent", "returning")
        self._trace.sent(pose)
        self._goal.send(pose, "home", _Home(trip, self._trace))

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
            self._goal.cancel()
        elif decision == "start" and self._origin.read():
            self.start(trip)

    @override
    def start(self, trip: _Journey) -> None:
        if self._goal.ready():
            self._origin.read()[0].home()
        else:
            trip.goal("stop", "unavailable")


@final
@dataclass(frozen=True)
class _Route(_Journey):
    """Deliver operator, action and localization events to the current trip."""

    _trip: Current[Coordinating]
    _follow: FollowRequest
    _clock: Clock
    _motion: _Motion

    @override
    def available(self) -> bool:
        return self._motion.available()

    @override
    def status(self) -> HomeStatus:
        return self._trip.read().status()

    @override
    def goal(self, event: Event, label: str) -> None:
        self._trip.record(self._trip.read().goal(event, label))

    @override
    def change(self, event: Change) -> None:
        self._motion.observe()
        trip, decision = self._trip.read().change(
            event,
            fresh=self._motion.available(),
            released=self._follow.released(),
            now=self._clock.now(),
        )
        self._trip.record(trip)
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
            return
        if self._follow.status()[1] in {"scan", "scanning"}:
            self._follow.stop()
        self._follow.update()
        self.change("recovering" if status.data == "recovering" else "failed")


@final
@dataclass(frozen=True)
class _Localization:
    """Keep the recovery veto active even before a planner reservation."""

    _ready: Current[bool]
    _trip: _Journey

    def __call__(self, status: String) -> None:
        self._ready.record(status.data == "ready")
        self._trip.recover(status)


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
        pursuit, target = self._follow.status()
        home, event = self._trip.status()
        return Status(pursuit, target, (home, event), self._follow.released())


class _Connection(Protocol):
    """Connect ROS endpoints to one navigation event loop."""

    def inhibit(self) -> Publisher: ...
    def connect(
        self,
        trip: _Journey,
        origin: Latest[Home],
        destination: tuple[Callable[[PoseStamped], None], Buffer],
    ) -> None: ...
    def client(self) -> ActionClient: ...
    def navigation(
        self,
        action: Endpoint,
        controls: Inputs,
        mapping: tuple[Buffer, ...] = (),
        *,
        trace: Measurements = _SILENT,
    ) -> Navigation: ...


@final
@dataclass(frozen=True)
class Nav2(_Connection):
    """Build the navigation endpoints owned by a ROS node."""

    _node: Node
    _rotations: tuple[Rotation, ...] = ()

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
        controls: Inputs,
        mapping: tuple[Buffer, ...] = (),
        *,
        trace: Measurements = _SILENT,
    ) -> Navigation:
        """Keep the Home trip local to the same event loop as the pursuit."""
        transport = Transport(action, controls)
        ready = Current(_initial=True)
        pursuit = Follow(self._node, transport, self._rotations, ready.read)(
            controls.stop, controls
        )
        origin: Latest[Home] = Latest()
        drive = _Drive(origin, controls.stop, transport, trace)
        trip = _Route(
            Current[Coordinating](Trip(Return())),
            pursuit,
            Timed(self._node),
            drive,
        )
        self._node.create_subscription(
            String,
            "/localization/recovery",
            controls(_Localization(ready, trip)),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        if mapping:
            self.connect(
                trip,
                origin,
                (partial(drive.send, trip), mapping[0]),
            )
        return _Commands(pursuit, trip)

    @override
    def connect(
        self,
        trip: _Journey,
        origin: Latest[Home],
        destination: tuple[Callable[[PoseStamped], None], Buffer],
    ) -> None:
        """Bind Home to the same event loop when a map is available."""
        goal, buffer = destination
        origin.write(
            homed.Homed(
                buffer,
                goal,
                Destination(),
                Recent(
                    Timed(self._node),
                    homed.HOME_MAP_TIMEOUT,
                    homed.HOME_MAP_SKEW,
                ),
            )
        )
        trip.change("refresh")
