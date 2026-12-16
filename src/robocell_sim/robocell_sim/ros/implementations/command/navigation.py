"""Shared Nav2 ownership for interactive and headless clients."""

import time
from collections.abc import Callable
from dataclasses import dataclass, field, replace
from typing import Literal, final, override

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action.client import ActionClient, ClientGoalHandle
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future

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
from robocell_sim.ros.interfaces.navigation import (
    Endpoint,
    Mode,
    Navigation,
    Status,
)
from robocell_sim.ros.messages import Buffer, PoseStamped

Change = Literal["request", "stop", "refresh"]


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
    """Manual stop, event delivery and optional measurements."""

    stop: Callable[[], None]
    dispatch: Dispatch
    trace: Trace = Trace()


@final
@dataclass(frozen=True)
class Trip:
    """Keep the Home decision and its ROS feedback together."""

    state: Return = field(default_factory=Return)
    event: str = "ready"
    goals: tuple[ClientGoalHandle, ...] = ()


@final
@dataclass(frozen=True)
class Commands(Navigation):
    """Serialize operator requests with asynchronous navigation results."""

    _follow: FollowRequest
    _trip: Callable[[], Trip]
    _available: Callable[[], bool]
    _change: Callable[[Change], None]

    @override
    def toggle(self, mode: Mode) -> None:
        busy = self._trip().state.busy()
        if mode == "follow":
            if not busy:
                self._follow.toggle()
        elif busy:
            self.stop()
        elif self.available():
            self._change("request")

    @override
    def stop(self) -> None:
        self._follow.stop()
        self._change("stop")

    @override
    def update(self) -> None:
        self._follow.update()
        self._change("refresh")

    @override
    def available(self) -> bool:
        return self._trip().state.available() and self._available()

    @override
    def released(self) -> bool:
        return (
            not self._trip().state.busy() and self._follow.status().pursuit.released()
        )

    @override
    def status(self) -> Status:
        follow = self._follow.status()
        trip = self._trip()
        return Status(follow.pursuit, follow.event, trip.state, trip.event)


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


def navigation(
    node: Node, action: Endpoint, controls: Controls, mapping: Buffer | None = None
) -> Navigation:
    """Keep the Home trip local to the same event loop as the pursuit."""
    pursuit = follow(node, action, controls.stop, controls.dispatch)
    trip = Trip()
    if mapping is None:
        return Commands(pursuit, lambda: trip, lambda: False, lambda _: None)

    def finish(future: Future) -> None:
        nonlocal trip
        response = future.result()
        status = response.status if response is not None else GoalStatus.STATUS_UNKNOWN
        trip = Trip(
            trip.state.event(
                "succeeded" if status == GoalStatus.STATUS_SUCCEEDED else "finished"
            ),
            {
                GoalStatus.STATUS_SUCCEEDED: "reached",
                GoalStatus.STATUS_CANCELED: "canceled",
            }.get(status, "ended"),
        )
        controls.trace.completed(status)
        change("refresh")

    def accept(future: Future) -> None:
        nonlocal trip
        goal = future.result()
        if goal is None or not goal.accepted:
            trip = Trip(trip.state.event("rejected"), "rejected")
            controls.trace.rejected()
        else:
            trip = Trip(trip.state.event("accepted"), "returning", (goal,))
            goal.get_result_async().add_done_callback(controls.dispatch(finish))
        change("refresh")

    def send(pose: PoseStamped) -> None:
        nonlocal trip
        trip = Trip(trip.state.event("sent"), "returning")
        controls.trace.sent(pose)
        action.send_goal_async(homed.goal(pose)).add_done_callback(
            controls.dispatch(accept)
        )

    def canceled(future: Future, goal: ClientGoalHandle) -> None:
        nonlocal trip
        response = future.result()
        if (
            trip.goals
            and trip.goals[0] is goal
            and (response is None or not response.goals_canceling)
        ):
            trip = replace(trip, state=trip.state.event("refused"), event="refused")

    def change(event: Change) -> None:
        nonlocal trip
        if event == "request":
            trip = Trip(trip.state.event("request"), "waiting")
            controls.stop()
            pursuit.stop()
        origin.observe()
        if trip.state.busy() and (event == "stop" or not origin.available()):
            trip = replace(trip, state=trip.state.event("stop"), event="canceled")
        decision = trip.state.decision(released=pursuit.status().pursuit.released())
        if decision in {"cancel", "hold"}:
            controls.stop()
        if decision == "cancel":
            trip = replace(trip, state=trip.state.event("cancel"), event="canceling")
            goal = trip.goals[0]
            goal.cancel_goal_async().add_done_callback(
                controls.dispatch(lambda future: canceled(future, goal))
            )
        elif decision == "start":
            if action.server_is_ready():
                origin.home()
            else:
                trip = Trip(trip.state.event("stop"), "unavailable")

    def recover(status: String) -> None:
        nonlocal trip
        state = trip.state
        if status.data == "ready":
            state = state.event("ready")
        elif status.data == "recovering":
            state = state.event("recovering")
        else:
            state = state.event("failed")
        trip = replace(trip, state=state)
        change("refresh")

    origin = homed.Homed(
        mapping,
        send,
        [],
        Recent(Timed(node), homed.HOME_MAP_TIMEOUT, homed.HOME_MAP_SKEW),
    )
    node.create_subscription(
        String,
        "/localization/recovery",
        controls.dispatch(recover),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    change("refresh")
    return Commands(pursuit, lambda: trip, origin.available, change)
