"""Shared Nav2 ownership for interactive and headless clients."""

import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import final, override

from action_msgs.msg import GoalStatus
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
from robocell_sim.robot.interfaces.coordinating import (
    Change,
    Coordinating,
)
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
from robocell_sim.ros.messages import Bool, Buffer, PoseStamped


def inhibit(node: Node) -> Publisher:
    """Connect to the mux lock before navigation starts."""
    return node.create_publisher(Bool, "/navigation/inhibit", 1)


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
class Commands(Navigation):
    """Serialize operator requests with asynchronous navigation results."""

    _follow: FollowRequest
    _trip: Callable[[], Coordinating]
    _available: Callable[[], bool]
    _change: Callable[[Change], None]

    @override
    def toggle(self, mode: Mode) -> None:
        self._change(mode)

    @override
    def stop(self) -> None:
        self._change("stop")

    @override
    def update(self) -> None:
        self._follow.update()
        self._change("refresh")

    @override
    def available(self) -> bool:
        home, _ = self._trip().status()
        return home.available() and self._available()

    @override
    def released(self) -> bool:
        home, _ = self._trip().status()
        return not home.busy() and self._follow.status().pursuit.released()

    @override
    def status(self) -> Status:
        follow = self._follow.status()
        home, event = self._trip().status()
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
    node: Node, action: Endpoint, controls: Controls, mapping: Buffer | None = None
) -> Navigation:
    """Keep the Home trip local to the same event loop as the pursuit."""
    pursuit = follow(node, action, controls.stop, controls.dispatch)
    clock = Timed(node)
    trip: Coordinating = Trip(Return())
    pending: tuple[Future, ...] = ()
    goals: tuple[ClientGoalHandle, ...] = ()

    def finish(future: Future) -> None:
        nonlocal trip, pending, goals
        if not pending or pending[0] is not future:
            return
        pending = ()
        goals = ()
        response = future.result()
        status = response.status if response is not None else GoalStatus.STATUS_UNKNOWN
        trip = trip.goal(
            "succeeded" if status == GoalStatus.STATUS_SUCCEEDED else "finished",
            {
                GoalStatus.STATUS_SUCCEEDED: "reached",
                GoalStatus.STATUS_CANCELED: "canceled",
            }.get(status, "ended"),
        )
        controls.trace.completed(status)
        change("refresh")

    def accept(future: Future) -> None:
        nonlocal trip, pending, goals
        if not pending or pending[0] is not future:
            return
        pending = ()
        goal = future.result()
        if goal is None or not goal.accepted:
            trip = trip.goal("rejected", "rejected")
            controls.trace.rejected()
        else:
            trip = trip.goal("accepted", "returning")
            goals = (goal,)
            pending = (goal.get_result_async(),)
            pending[0].add_done_callback(controls.dispatch(finish))
        change("refresh")

    def send(pose: PoseStamped) -> None:
        nonlocal trip, pending
        trip = trip.goal("sent", "returning")
        controls.trace.sent(pose)
        pending = (action.send_goal_async(homed.goal(pose)),)
        pending[0].add_done_callback(controls.dispatch(accept))

    def canceled(future: Future) -> None:
        nonlocal trip
        response = future.result()
        if (
            pending
            and pending[-1] is future
            and (response is None or not response.goals_canceling)
        ):
            trip = trip.goal("refused", "refused")

    def available() -> bool:
        return origin is not None and origin.available()

    def change(event: Change) -> None:
        nonlocal trip, pending
        if origin is not None:
            origin.observe()
        trip, decision = trip.change(
            event,
            fresh=available(),
            released=pursuit.status().pursuit.released(),
            now=clock.now(),
        )
        if decision in {"stop", "hold", "cancel"}:
            controls.stop()
        if decision == "follow":
            pursuit.toggle()
        elif decision == "stop":
            pursuit.stop()
            change("refresh")
        elif decision == "cancel":
            cancellation = goals[0].cancel_goal_async()
            pending = (pending[0], cancellation)
            cancellation.add_done_callback(controls.dispatch(canceled))
        elif decision == "start" and origin is not None:
            if action.server_is_ready():
                origin.home()
            else:
                trip = trip.goal("stop", "unavailable")

    def recover(status: String) -> None:
        if status.data == "ready":
            change("ready")
        elif status.data == "recovering":
            change("recovering")
        else:
            change("failed")

    origin = (
        homed.Homed(
            mapping,
            send,
            [],
            Recent(clock, homed.HOME_MAP_TIMEOUT, homed.HOME_MAP_SKEW),
        )
        if mapping is not None
        else None
    )
    if origin is not None:
        node.create_subscription(
            String,
            "/localization/recovery",
            controls.dispatch(recover),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        change("refresh")
    return Commands(pursuit, lambda: trip, available, change)
