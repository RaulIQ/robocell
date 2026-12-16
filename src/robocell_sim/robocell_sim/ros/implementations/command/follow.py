"""Connect operator intent, target observations and Nav2 for one client."""

from collections.abc import Callable
from dataclasses import dataclass, replace
from typing import final

from action_msgs.msg import GoalStatus
from rclpy.action.client import ClientGoalHandle
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from std_msgs.msg import Bool

from robocell_sim.robot.implementations.detection.recent import Recent
from robocell_sim.robot.implementations.following.pursuit import Pursuit
from robocell_sim.ros.implementations.clock.timed import Timed
from robocell_sim.ros.implementations.command import navigated
from robocell_sim.ros.implementations.command.requested import Requested
from robocell_sim.ros.interfaces.follow_request import Dispatch, FollowRequest, String
from robocell_sim.ros.interfaces.navigation import Endpoint
from robocell_sim.ros.messages import PoseStamped


@final
@dataclass(frozen=True)
class _Follow:
    """Expose commands and a snapshot of the current pursuit."""

    toggle: Callable[[], None]
    stop: Callable[[], None]
    update: Callable[[], None]
    status: Callable[[], Requested]


def follow(
    node: Node, navigation: Endpoint, halt: Callable[[], None], dispatch: Dispatch
) -> FollowRequest:
    """Serialize observations and Nav2 results on the client's event loop."""
    state = Requested(Pursuit(_intent="stop", _stage="idle", _visible=False))
    active: tuple[ClientGoalHandle, bool] | tuple[()] = ()
    recent = Recent(Timed(node), 1_000_000_000 - 1, 10_000_000)
    enabled = node.create_publisher(
        Bool,
        "/follow/enabled",
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    failed = node.create_publisher(PoseStamped, "/follow/failed_viewpoint", 1)

    def finished(future: Future, pose: PoseStamped, search: bool) -> None:
        nonlocal state, active
        active = ()
        response = future.result()
        status = response.status if response is not None else GoalStatus.STATUS_UNKNOWN
        if (
            search
            and state.pursuit.searching()
            and state.target
            and status in {GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_SUCCEEDED}
        ):
            state = state.goal(
                "blocked",
                "inspected" if status == GoalStatus.STATUS_SUCCEEDED else "blocked",
            )
            failed.publish(pose)
            return
        state = state.goal(
            "arrived" if search else "idle",
            "canceled" if status == GoalStatus.STATUS_CANCELED else "ended",
        )
        transition()

    def accepted(future: Future, pose: PoseStamped, search: bool) -> None:
        nonlocal state, active
        handle = future.result()
        if handle is None or not handle.accepted:
            state = state.goal("arrived" if search else "idle", "rejected")
            return
        active = (handle, search)
        state = (
            state.goal("viewpoint", "searching")
            if search
            else state.goal("active", "following")
        )
        handle.get_result_async().add_done_callback(
            dispatch(lambda result: finished(result, pose, search))
        )
        transition()

    def cancelled(future: Future, handle: ClientGoalHandle, search: bool) -> None:
        nonlocal state
        response = future.result()
        if (
            active
            and active[0] is handle
            and (response is None or not response.goals_canceling)
        ):
            state = state.goal("viewpoint" if search else "active", "refused")

    def transition() -> None:
        nonlocal state
        if state.target and not recent(state.stamp):
            state = state.lose("stale")
        if state.pursuit.stopping():
            halt()
        decision = state.pursuit.decision()
        if decision == "cancel" and active:
            handle, search = active
            state = state.goal(
                "pending", "lost" if state.pursuit.requested() else "canceling"
            )
            handle.cancel_goal_async().add_done_callback(
                dispatch(lambda future: cancelled(future, handle, search))
            )
        elif decision == "start" and state.target:
            if not navigation.server_is_ready():
                state = replace(state, event="unavailable")
                return
            pose = state.target[0]
            search = state.pursuit.searching()
            halt()
            state = state.goal("pending", "starting")
            navigation.send_goal_async(
                navigated.goal(pose, search=search)
            ).add_done_callback(dispatch(lambda future: accepted(future, pose, search)))

    def offer(message: PoseStamped, *, search: bool) -> None:
        nonlocal state
        candidate = state.offer(message, search=search)
        if candidate is not state and recent(candidate.stamp):
            state = candidate
            transition()

    def toggle() -> None:
        nonlocal state
        state = state.toggle()
        enabled.publish(Bool(data=state.pursuit.requested()))
        transition()

    def stop() -> None:
        if state.pursuit.requested():
            toggle()

    def status(message: String) -> None:
        nonlocal state
        if message.data == "detected":
            if state.pursuit.searching():
                state = state.lose("reacquired")
                transition()
            elif not state.pursuit.requested():
                state = replace(state, event="detected")
        elif message.data == "search expired":
            if state.pursuit.searching() or not state.target:
                state = state.lose("expired")
                stop()
                state = replace(state, event="expired")
        elif message.data == "stale":
            update()
        elif not state.pursuit.searching():
            state = state.lose(message.data)
            transition()

    def update() -> None:
        if (state.target and not recent(state.stamp)) or state.pursuit.stopping():
            transition()

    node.create_subscription(
        PoseStamped, "/goal_update", dispatch(lambda msg: offer(msg, search=False)), 1
    )
    node.create_subscription(
        PoseStamped,
        "/follow/search_goal",
        dispatch(lambda msg: offer(msg, search=True)),
        1,
    )
    node.create_subscription(String, "/target/status", dispatch(status), 1)
    node.create_subscription(String, "/follow/search_status", dispatch(status), 1)
    return _Follow(toggle, stop, update, lambda: state)
