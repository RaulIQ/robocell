"""Shared Nav2 ownership for interactive and headless clients."""

import time
from collections.abc import Callable
from dataclasses import dataclass, field, replace
from typing import TYPE_CHECKING, final, override

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action.client import ActionClient, ClientGoalHandle
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future

from robocell_sim.display.interfaces.follow_view import FollowView
from robocell_sim.robot.implementations.detection.recent import Recent
from robocell_sim.robot.implementations.following.returning import Return
from robocell_sim.ros.implementations.clock.timed import Timed
from robocell_sim.ros.implementations.command import homed
from robocell_sim.ros.implementations.command.follow import follow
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
    Routing,
)
from robocell_sim.ros.messages import Buffer, PoseStamped

if TYPE_CHECKING:
    from robocell_sim.robot.interfaces.returning import Event


@final
@dataclass(frozen=True)
class Trace:
    """Optional measurements of the Home action for experiments."""

    sent: Callable[[PoseStamped], None] = lambda _: None
    completed: Callable[[int], None] = lambda _: None
    rejected: Callable[[], None] = lambda: None


@final
@dataclass(frozen=True)
class Controls:
    """Client feedback, manual stop and event delivery."""

    view: FollowView
    stop: Callable[[], None]
    dispatch: Dispatch
    trace: Trace = Trace()


@final
@dataclass(frozen=True)
class Trip:
    """Keep the Home decision and its ROS feedback together."""

    state: Return = field(default_factory=Return)
    message: str = "Home ready"
    goals: tuple[ClientGoalHandle, ...] = ()


@final
@dataclass(frozen=True)
class Commands(Navigation):
    """Serialize operator requests with asynchronous navigation results."""

    _follow: FollowRequest
    _trip: list[Trip]
    _available: Callable[[], bool]
    _route: tuple[Callable[[], None], Callable[[], None]]

    @override
    def toggle(self, mode: Mode) -> None:
        trip = self._trip[0]
        if mode == "follow":
            if not trip.state.busy():
                self._follow.toggle()
        elif trip.state.busy():
            self.stop()
        elif self.available():
            self._request(trip)

    def _request(self, trip: Trip) -> None:
        stop, transition = self._route
        self._trip[0] = Trip(
            trip.state.event("request"), "Waiting for navigation"
        )
        stop()
        self._follow.stop()
        transition()

    @override
    def stop(self) -> None:
        trip = self._trip[0]
        if trip.state.busy():
            self._trip[0] = replace(
                trip, state=trip.state.event("stop"), message="Home canceled"
            )
        self._follow.stop()
        self._route[1]()

    @override
    def update(self) -> None:
        self._follow.expire()
        self._route[1]()

    @override
    def available(self) -> bool:
        return self._trip[0].state.available() and self._available()

    @override
    def released(self) -> bool:
        return not self._trip[0].state.busy() and self._follow.released()


def shutdown(commands: Navigation, dispatch: Callable[[], None]) -> None:
    """Drain callbacks briefly to cancel goals still awaiting acceptance."""
    commands.stop()
    deadline = time.monotonic() + 1.0
    while not commands.released() and time.monotonic() < deadline:
        dispatch()
        time.sleep(0.01)


def client(node: Node) -> ActionClient:
    """Connect to the autonomous navigation endpoint."""
    return ActionClient(node, NavigateToPose, "/navigate_to_pose")


@final
@dataclass(frozen=True)
class _Route(Routing):
    """Translate Home action responses into robot events."""

    action: Endpoint
    controls: Controls
    trip: list[Trip]
    transition: Callable[[], None]

    def _finish(self, future: Future) -> None:
        response = future.result()
        status = (
            response.status
            if response is not None
            else GoalStatus.STATUS_UNKNOWN
        )
        event: Event = (
            "succeeded" if status == GoalStatus.STATUS_SUCCEEDED else "finished"
        )
        self.trip[0] = Trip(
            self.trip[0].state.event(event),
            {
                GoalStatus.STATUS_SUCCEEDED: "Home reached",
                GoalStatus.STATUS_CANCELED: "Home canceled",
            }.get(status, "Home navigation ended"),
        )
        self.controls.trace.completed(status)
        self.transition()

    def _accept(self, future: Future) -> None:
        goal = future.result()
        state = self.trip[0].state
        if goal is None or not goal.accepted:
            self.trip[0] = Trip(state.event("rejected"), "Home goal rejected")
            self.controls.trace.rejected()
        else:
            self.trip[0] = Trip(
                state.event("accepted"), "Returning home", (goal,)
            )
            goal.get_result_async().add_done_callback(
                self.controls.dispatch(self._finish)
            )
        self.transition()

    @override
    def send(self, pose: PoseStamped) -> None:
        self.trip[0] = Trip(self.trip[0].state.event("sent"), "Returning home")
        self.controls.trace.sent(pose)
        self.action.send_goal_async(homed.goal(pose)).add_done_callback(
            self.controls.dispatch(self._accept)
        )

    def _canceled(self, future: Future, goal: ClientGoalHandle) -> None:
        trip = self.trip[0]
        response = future.result()
        if (
            trip.goals
            and trip.goals[0] is goal
            and (response is None or not response.goals_canceling)
        ):
            self.trip[0] = replace(
                trip,
                state=trip.state.event("refused"),
                message="Nav2 did not cancel Home",
            )

    def _cancel(self) -> None:
        trip = self.trip[0]
        self.trip[0] = replace(
            trip, state=trip.state.event("cancel"), message="Canceling home"
        )
        goal = trip.goals[0]
        goal.cancel_goal_async().add_done_callback(
            self.controls.dispatch(lambda future: self._canceled(future, goal))
        )

    @override
    def advance(self, origin: Home, *, released: bool) -> None:
        trip = self.trip[0]
        decision = trip.state.decision(released=released)
        if decision in {"cancel", "hold"}:
            self.controls.stop()
        if decision == "cancel":
            self._cancel()
        elif decision == "start":
            self._start(origin)

    def _start(self, origin: Home) -> None:
        if self.action.server_is_ready():
            origin.home()
        else:
            self.trip[0] = Trip(
                self.trip[0].state.event("stop"), "Nav2 unavailable"
            )

    @override
    def recover(self, status: String) -> None:
        trip = self.trip[0]
        event: Event = "failed"
        if status.data == "ready":
            event = "ready"
        elif status.data == "recovering":
            event = "recovering"
        self.trip[0] = replace(trip, state=trip.state.event(event))
        self.transition()


def _display(feedback: FollowView, trip: Trip, *, fresh: bool) -> None:
    feedback.button("Cancel home" if trip.state.busy() else "Home")
    feedback.enabled(value=fresh and trip.state.available())
    if not fresh:
        feedback.status("SLAM unavailable")
    elif not trip.state.available():
        feedback.status("Home stopped because localization recovery failed")
    elif trip.state.paused():
        feedback.status("Home paused for localization")
    else:
        feedback.status(trip.message)


def _mapping(node: Node, route: _Route, buffer: Buffer) -> homed.Homed:
    node.create_subscription(
        String,
        "/localization/recovery",
        route.controls.dispatch(route.recover),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    return homed.Homed(
        buffer,
        route.send,
        [],
        Recent(Timed(node), homed.HOME_MAP_TIMEOUT, homed.HOME_MAP_SKEW),
    )


def _refresh(
    route: _Route,
    origin: Home,
    pursuit: FollowRequest,
    feedback: FollowView,
) -> None:
    origin.observe()
    fresh = origin.available()
    trip = route.trip[0]
    if not fresh and trip.state.busy():
        route.trip[0] = replace(
            trip, state=trip.state.event("stop"), message="Home canceled"
        )
    route.advance(origin, released=pursuit.released())
    busy = route.trip[0].state.busy()
    if busy or pursuit.released():
        route.controls.view.enabled(value=not busy)
    _display(feedback, route.trip[0], fresh=fresh)


def navigation(
    node: Node,
    action: Endpoint,
    controls: Controls,
    mapping: tuple[Buffer, FollowView] | None = None,
) -> Navigation:
    """Route both clients through the same action and recovery callbacks."""
    pursuit = follow(
        node, action, controls.view, controls.stop, controls.dispatch
    )
    trip = [Trip()]
    if mapping is None:
        return Commands(
            pursuit, trip, lambda: False, (controls.stop, lambda: None)
        )
    buffer, feedback = mapping
    route = _Route(
        action,
        controls,
        trip,
        lambda: _refresh(route, origin, pursuit, feedback),
    )
    origin = _mapping(node, route, buffer)
    route.transition()
    return Commands(
        pursuit, trip, origin.available, (controls.stop, route.transition)
    )
