"""Connect operator intent, target observations and Nav2 for one client."""

from collections.abc import Callable
from dataclasses import dataclass, replace
from functools import partial
from typing import final

from action_msgs.msg import GoalStatus
from rclpy.action.client import ClientGoalHandle
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from std_msgs.msg import Bool

from robocell_sim.robot.implementations.detection.recent import Recent
from robocell_sim.robot.implementations.following.pursuit import Pursuit
from robocell_sim.robot.interfaces.pursuing import Event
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
    active: tuple[ClientGoalHandle, ...] = ()
    pending: tuple[Future, ...] = ()
    clock = Timed(node)
    skew = 10_000_000
    recent = Recent(clock, 1_000_000_000 - 1, skew)
    fresh = Recent(clock, _skew=skew)
    enabled = node.create_publisher(
        Bool,
        "/follow/enabled",
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    failed = node.create_publisher(PoseStamped, "/follow/failed_viewpoint", 1)

    def complete(event: Event, pose: PoseStamped) -> None:
        nonlocal state
        outcome = state.pursuit.event(
            event,
            changed=bool(state.target)
            and state.target[0].pose.position != pose.pose.position,
        )
        state = state.goal(outcome)
        if outcome.report:
            failed.publish(pose)
        transition()

    def finished(handle: ClientGoalHandle, pose: PoseStamped, future: Future) -> None:
        nonlocal active
        if not active or active[0] is not handle:
            return
        active = ()
        response = future.result()
        status = response.status if response is not None else GoalStatus.STATUS_UNKNOWN
        events: dict[int, Event] = {
            GoalStatus.STATUS_CANCELED: "canceled",
            GoalStatus.STATUS_ABORTED: "aborted",
            GoalStatus.STATUS_SUCCEEDED: "succeeded",
        }
        complete(events.get(status, "finished"), pose)

    def accepted(pose: PoseStamped, future: Future) -> None:
        nonlocal state, active, pending
        if not pending or pending[0] is not future:
            return
        pending = ()
        handle = future.result()
        if handle is None or not handle.accepted:
            complete("rejected", pose)
            return
        active = (handle,)
        state = state.goal(state.pursuit.event("accepted"))
        transition()
        handle.get_result_async().add_done_callback(
            dispatch(partial(finished, handle, pose))
        )

    def cancelled(handle: ClientGoalHandle, future: Future) -> None:
        nonlocal state
        response = future.result()
        if (
            active
            and active[0] is handle
            and (response is None or not response.goals_canceling)
        ):
            state = state.goal(state.pursuit.event("refused"))

    def transition() -> None:
        nonlocal state, pending
        if state.target and not recent(state.stamp):
            state = state.lose("stale")
        if state.pursuit.stopping():
            halt()
        decision = state.pursuit.decision()
        if decision == "cancel" and active:
            handle = active[0]
            state = state.goal(state.pursuit.event("cancel"))
            handle.cancel_goal_async().add_done_callback(
                dispatch(partial(cancelled, handle))
            )
        elif decision == "start" and state.target:
            if not navigation.server_is_ready():
                state = replace(state, event="unavailable")
                return
            pose = state.target[0]
            search = state.pursuit.searching()
            halt()
            state = state.goal(state.pursuit.event("sent"))
            pending = (navigation.send_goal_async(navigated.goal(pose, search=search)),)
            pending[0].add_done_callback(dispatch(partial(accepted, pose)))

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
            if (
                state.pursuit.searching()
                or not state.target
                or not fresh(state.stamp)
            ):
                state = state.lose("expired")
                stop()
                state = replace(state, event="expired")
        elif message.data == "stale":
            update()
        elif not state.pursuit.searching():
            state = state.lose(message.data)
            transition()

    def update() -> None:
        if (
            (state.target and not recent(state.stamp))
            or state.pursuit.stopping()
            or state.pursuit.decision() == "cancel"
        ):
            transition()

    node.create_subscription(
        PoseStamped, "/goal_update", dispatch(partial(offer, search=False)), 1
    )
    node.create_subscription(
        PoseStamped,
        "/follow/search_goal",
        dispatch(partial(offer, search=True)),
        1,
    )
    node.create_subscription(String, "/target/status", dispatch(status), 1)
    node.create_subscription(String, "/follow/search_status", dispatch(status), 1)
    return _Follow(toggle, stop, update, lambda: state)
