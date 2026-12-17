"""The control panel and experiments share one navigation lifecycle."""

import queue
import secrets
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from functools import partial
from itertools import pairwise
from types import SimpleNamespace
from typing import final, override

import pytest
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from hamcrest import assert_that, contains_exactly, equal_to, less_than
from nav2_msgs.action import NavigateToPose
from rclpy.action.server import ActionServer, ServerGoalHandle
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.task import Future
from rclpy.time import Time
from robocell_sim.display.implementations.control.deferred import Deferred
from robocell_sim.ros.implementations.command.navigation import (
    Controls,
    Trace,
    client,
    inhibit,
    navigation,
    shutdown,
)
from robocell_sim.ros.interfaces.follow_request import String
from robocell_sim.ros.interfaces.navigation import Endpoint, Navigation
from robocell_sim.ros.messages import Bool, Buffer, PoseStamped

from test.expiry import expiry, session
from test.held import Held
from test.mapped import mapped


@final
@dataclass(frozen=True)
class Goal:
    """Hold the result until the simulated robot finishes moving."""

    result: Future
    cancellations: list[Future]


def _finish(goal: Goal, status: int = GoalStatus.STATUS_CANCELED) -> None:
    goal.result.set_result(
        NavigateToPose.Impl.GetResultService.Response(
            status=status
        )
    )


@final
@dataclass(frozen=True)
class _Nav2(Endpoint):
    """Keep goal acceptance independent of result and cancellation timing."""

    goals: list[str]
    pending: list[Future]
    _positions: list[float] = field(default_factory=list)

    @override
    def server_is_ready(self) -> bool:
        """Advertise availability without accepting overlapping goals."""
        return not self.pending

    @override
    def send_goal_async(self, goal: NavigateToPose.Goal) -> Future:
        """Record the selected behavior tree."""
        self.goals.append(goal.behavior_tree.split("/")[-1])
        self._positions.append(goal.pose.pose.position.x)
        self.pending.append(Future())
        return self.pending[-1]


def _acknowledge(endpoint: _Nav2) -> Goal:
    goal = Goal(Future(), [])

    def cancel() -> Future:
        goal.cancellations.append(Future())
        return goal.cancellations[-1]

    endpoint.pending.pop(0).set_result(
        SimpleNamespace(
            accepted=True,
            get_result_async=lambda: goal.result,
            cancel_goal_async=cancel,
        )
    )
    return goal


Session = tuple[
    Navigation,
    _Nav2,
    dict[str, Callable[..., None]],
    Deferred,
    Buffer,
]


def _node() -> Node:
    context = Context()
    context.init(domain_id=secrets.SystemRandom().randint(0, 101))
    return Node(
        f"navigation{secrets.token_hex(4)}",
        context=context,
        cli_args=["--ros-args", "-r", "/follow/enabled:=~/enabled"],
    )


@pytest.fixture
def robot() -> Node:
    """Provide an isolated node for observing the client's request."""
    return _node()


def _map(node: Node) -> Buffer:
    buffer = Buffer()
    buffer.set_transform(mapped(node.get_clock().now().nanoseconds), "test")
    return buffer


def _session(
    *,
    deferred: bool,
    stop: Callable[[], None] = lambda: None,
    create: Callable[[], Node] = _node,
) -> Session:
    return simulation(
        (create(), Deferred(queue.SimpleQueue())),
        [],
        deferred=deferred,
        stop=stop,
    )


def simulation(
    context: tuple[Node, Deferred],
    positions: list[float],
    *,
    deferred: bool,
    stop: Callable[[], None] = lambda: None,
) -> Session:
    """Track submitted positions and ROS messages on one simulated clock."""
    node, events = context
    node.set_parameters([Parameter("use_sim_time", value=True)])
    node.get_clock().set_ros_time_override(Time(seconds=13))
    buffer = _map(node)
    endpoint = _Nav2([], [], positions)
    commands = navigation(
        node,
        endpoint,
        Controls(
            stop,
            events.callback if deferred else lambda callback: callback,
        ),
        mapping=buffer,
    )
    commands.update()
    callbacks = {item.topic_name: item.callback for item in node.subscriptions}
    return commands, endpoint, callbacks, events, buffer


def _tick(run: Session) -> None:
    commands, _, _, events, _ = run
    events.dispatch()
    commands.update()


def _accept(run: Session) -> Goal:
    _, endpoint, _, _, _ = run
    goal = _acknowledge(endpoint)
    _tick(run)
    return goal


def _follow(run: Session, tick: int = 0) -> None:
    commands, _, callbacks, _, _ = run
    commands.toggle("follow")
    callbacks["/goal_update"](_pose(tick))
    _tick(run)


def seek(run: Session) -> None:
    """Leave a viewpoint awaiting acceptance after losing the target."""
    _, endpoint, callbacks, _, _ = run
    _follow(run)
    pursuit = _acknowledge(endpoint)
    _tick(run)
    callbacks["/target/status"](String(data="lost"))
    callbacks["/follow/search_goal"](_pose(0))
    _tick(run)
    _finish(pursuit)
    _tick(run)


def _search(run: Session) -> Goal:
    seek(run)
    return _acknowledge(run[1])


def reject(run: Session) -> None:
    """Decline the pending goal before acceptance."""
    run[1].pending.pop().set_result(SimpleNamespace(accepted=False))
    _tick(run)


def _interrupt(run: Session) -> Goal:
    commands, _, callbacks, _, _ = run
    commands.toggle("home")
    goal = _accept(run)
    callbacks["/localization/recovery"](String(data="recovering"))
    _tick(run)
    return goal


def _resume(run: Session, outcome: str) -> None:
    commands, _, callbacks, _, buffer = run
    if outcome == "stop":
        commands.stop()
    if outcome == "stale":
        buffer.clear()
        commands.update()
    if outcome == "failed":
        callbacks["/localization/recovery"](String(data="failed"))
    callbacks["/localization/recovery"](String(data="ready"))


@pytest.mark.parametrize("deferred", [False, True])
def test_stop_holds_zero_until_a_pending_follow_goal_releases_nav2(
    *, deferred: bool
) -> None:
    """Keep Stop in effect across both acceptance and cancellation delays."""
    stops: list[float] = []
    run = _session(deferred=deferred, stop=lambda: stops.append(time.monotonic()))
    commands, endpoint, callbacks, _, _ = run
    _follow(run)
    stops.clear()
    commands.stop()
    immediate = bool(stops)
    goal = _accept(run)
    stops.clear()
    commands.update()
    held = bool(stops)
    _finish(goal)
    callbacks["/goal_update"](_pose(0))
    _tick(run)
    stops.clear()
    commands.update()
    assert_that(
        (immediate, held, stops, len(goal.cancellations), endpoint.goals),
        equal_to((True, True, [], 1, [""])),
        "Stop did not hold zero for the lifetime of the canceled Follow goal",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_an_old_viewpoint_cannot_replace_the_reacquired_cube(
    *, deferred: bool
) -> None:
    """Receive a delayed Search message after the new camera observation."""
    run = _session(deferred=deferred)
    _, endpoint, callbacks, _, _ = run
    search = _search(run)
    callbacks["/goal_update"](_pose(13))
    callbacks["/follow/search_goal"](_pose(12))
    _tick(run)
    _finish(search)
    _tick(run)
    assert_that(
        (len(search.cancellations), endpoint.goals),
        equal_to((1, ["", "search.xml", ""])),
        "a late viewpoint displaced the newer Follow goal",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_home_waits_for_follow_acceptance_and_completion(
    *, deferred: bool
) -> None:
    """Hand off only after the delayed Follow goal has ended."""
    run = _session(deferred=deferred)
    commands, endpoint, _, _, _ = run
    _follow(run)
    commands.toggle("home")
    goal = _accept(run)
    waiting = list(endpoint.goals)
    _finish(goal)
    _tick(run)
    assert_that(
        (waiting, len(goal.cancellations), endpoint.goals),
        equal_to(([""], 1, ["", "home.xml"])),
        "Home did not wait for Follow to end",
    )


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("outcome", ["ready", "failed", "stale", "stop"])
def test_only_successful_recovery_repeats_home(
    outcome: str, *, deferred: bool
) -> None:
    """Resume once unless the map or request became invalid."""
    run = _session(deferred=deferred)
    commands, endpoint, _, _, _ = run
    goal = _interrupt(run)
    _resume(run, outcome)
    _finish(goal)
    _tick(run)
    _tick(run)
    assert_that(
        (len(goal.cancellations), endpoint.goals, commands.released()),
        equal_to(
            (
                1,
                ["home.xml"] * (2 if outcome == "ready" else 1),
                outcome != "ready",
            )
        ),
        "Home did not cancel once or resumed without successful recovery",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_stop_during_home_acceptance_cancels_the_late_goal(
    *, deferred: bool
) -> None:
    """Keep the operator's Stop in effect across a delayed acceptance."""
    run = _session(deferred=deferred)
    commands, endpoint, callbacks, _, _ = run
    commands.toggle("home")
    commands.stop()
    goal = _accept(run)
    _finish(goal)
    callbacks["/goal_update"](_pose(0))
    _tick(run)
    assert_that(
        (len(goal.cancellations), endpoint.goals, commands.released()),
        equal_to((1, ["home.xml"], True)),
        "Stop did not cancel pending Home or a late sighting restarted motion",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_home_cancels_the_search_viewpoint_before_taking_over(
    *, deferred: bool
) -> None:
    """Wait for the Search result before starting Home."""
    run = _session(deferred=deferred)
    commands, endpoint, _, _, _ = run
    search = _search(run)
    _tick(run)
    commands.toggle("home")
    waiting = list(endpoint.goals)
    _finish(search)
    _tick(run)
    assert_that(
        (waiting, len(search.cancellations), endpoint.goals),
        equal_to((["", "search.xml"], 1, ["", "search.xml", "home.xml"])),
        "Home did not wait for the Search viewpoint to finish",
    )


def test_follow_cannot_interrupt_home() -> None:
    """Keep target sightings from taking back control during Home."""
    run = _session(deferred=False)
    commands, endpoint, _, _, _ = run
    commands.toggle("home")
    goal = _acknowledge(endpoint)
    _follow(run)
    assert_that(
        (len(goal.cancellations), endpoint.goals),
        equal_to((0, ["home.xml"])),
        "Follow interrupted an active Home goal",
    )


def test_shutdown_catches_acceptance_already_queued_on_the_panel() -> None:
    """Process acceptance while the panel closes."""
    commands, endpoint, _, events, _ = _session(deferred=True)
    commands.toggle("home")
    goal = _acknowledge(endpoint)
    _finish(goal)
    shutdown(commands, events.dispatch, inhibit(_node()))
    assert_that(
        (len(goal.cancellations), commands.released()),
        equal_to((1, True)),
        "closing the panel did not cancel its pending goal",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_shutdown_holds_stop_through_late_follow_acceptance_and_result(
    *, deferred: bool
) -> None:
    """Keep refreshing zero on both sides of late acceptance."""
    stops: list[float] = []
    run = _session(
        deferred=deferred, stop=lambda: stops.append(time.monotonic())
    )
    commands, endpoint, _, events, _ = run
    _follow(run)
    goal = _acknowledge(endpoint)
    pause = [lambda: None] * 31
    ticks: list[Callable[[], None]] = [
        *pause, events.dispatch, *pause, partial(_finish, goal), events.dispatch
    ]
    shutdown(
        commands, partial(next, (tick() for tick in ticks)), inhibit(_node())
    )
    assert_that(
        (
            len(goal.cancellations),
            commands.released(),
            max(
                end - start
                for start, end in pairwise((*stops, time.monotonic()))
            ),
        ),
        contains_exactly(1, equal_to(obj=True), less_than(0.25)),
        "Stop did not cover the full Follow cancellation interval",
    )


def test_shutdown_cannot_wait_forever_for_a_missing_home_result() -> None:
    """Hold manual priority until the deadline even with no Home result."""
    stops: list[float] = []
    commands, endpoint, _, events, _ = _session(
        deferred=False, stop=lambda: stops.append(time.monotonic())
    )
    commands.toggle("home")
    _acknowledge(endpoint)
    stops.clear()
    shutdown(commands, events.dispatch, inhibit(_node()))
    stops.append(time.monotonic())
    assert_that(
        (
            commands.released(),
            stops[-1] - stops[0],
            max(end - start for start, end in pairwise(stops)),
        ),
        contains_exactly(equal_to(obj=False), less_than(1.5), less_than(0.25)),
        "shutdown did not hold Stop during a bounded wait for Home",
    )


def test_shutdown_locks_nav2_if_acceptance_never_arrives() -> None:
    """Leave a non-expiring inhibit at the mux when the panel exits."""
    node = _node()
    locks: list[Bool] = []
    node.create_subscription(Bool, "/navigation/inhibit", locks.append, 1)
    commands, _, _, events, _ = _session(deferred=True)
    commands.toggle("home")
    shutdown(commands, events.dispatch, inhibit(node))
    _spin(node, locks)
    assert_that(
        locks,
        equal_to([Bool(data=True)]),
        "shutdown did not leave the pending Home goal inhibited",
    )


def _server(node: Node, frames: list[str]) -> ActionServer:
    def execute(goal: ServerGoalHandle) -> NavigateToPose.Result:
        frames.append(goal.request.pose.header.frame_id)
        goal.succeed()
        return NavigateToPose.Result()

    return ActionServer(node, NavigateToPose, "/navigate_to_pose", execute)


def _home(node: Node, outcomes: list[int]) -> Navigation:
    action = client(node)
    action.wait_for_server(timeout_sec=2.0)
    commands = navigation(
        node,
        action,
        Controls(
            lambda: None,
            lambda callback: callback,
            Trace(completed=outcomes.append),
        ),
        mapping=_map(node),
    )
    commands.toggle("home")
    return commands


def _spin(node: Node, outcomes: Sequence[object]) -> None:
    executor = SingleThreadedExecutor(context=node.context)
    executor.add_node(node)
    deadline = time.monotonic() + 3.0
    while not outcomes and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)


def test_home_reaches_a_ros_action_server_without_the_panel() -> None:
    """Exercise a complete action over ROS with a bounded wait."""
    node = _node()
    outcomes: list[int] = []
    frames: list[str] = []
    server = _server(node, frames)
    commands = _home(node, outcomes)
    _spin(node, outcomes)
    server.destroy()
    assert_that(
        (frames, outcomes, commands.released()),
        equal_to((["map"], [GoalStatus.STATUS_SUCCEEDED], True)),
        "Home did not finish through the ROS action endpoint",
    )


def test_invalid_recovery_status_cannot_impersonate_an_action_result() -> None:
    """Treat an unknown localization state as failed recovery."""
    commands, endpoint, callbacks, _, _ = _session(deferred=False)
    commands.toggle("home")
    goal = _acknowledge(endpoint)
    callbacks["/localization/recovery"](String(data="finished"))
    assert_that(
        (commands.released(), len(goal.cancellations)),
        equal_to((False, 1)),
        "an invalid recovery status released an active Home goal",
    )


@pytest.mark.parametrize("response", ["acceptance", "result"])
def test_a_replayed_home_callback_cannot_release_another_trip(response: str) -> None:
    node = _node()
    callbacks: queue.SimpleQueue[Callable[[], None]] = queue.SimpleQueue()
    events = Deferred(callbacks)
    endpoint = _Nav2([], [])
    commands = navigation(
        node, endpoint, Controls(lambda: None, events.callback), mapping=_map(node)
    )
    commands.toggle("home")
    first = _acknowledge(endpoint)
    acceptance = callbacks.get_nowait()
    acceptance()
    _finish(first)
    result = callbacks.get_nowait()
    result()
    commands.toggle("home")
    second = _acknowledge(endpoint)
    events.dispatch()
    if response == "acceptance":
        acceptance()
    else:
        result()
    events.dispatch()
    commands.stop()
    assert_that(
        (len(first.cancellations), len(second.cancellations)),
        equal_to((0, 1)),
        "a repeated Home callback did not leave the current goal intact",
    )


def refuse(goal: Goal) -> None:
    """Deny the last request to cancel this goal."""
    goal.cancellations[-1].set_result(CancelGoal.Response())


def cancel(run: Session) -> Goal:
    """Stop an active Home goal before receiving a response."""
    commands, *_ = run
    commands.toggle("home")
    goal = _accept(run)
    commands.stop()
    return goal


def stopped(run: Session) -> Goal:
    """Stop an active Home goal and refuse cancellation."""
    goal = cancel(run)
    refuse(goal)
    return goal


def advance(run: Session, elapsed: int) -> None:
    """Update navigation after elapsed simulation nanoseconds."""
    _, _, callbacks, _, _ = run
    stamp = Time(seconds=13, nanoseconds=elapsed).to_msg()
    callbacks["/clock"](SimpleNamespace(clock=stamp))
    _tick(run)


def late(run: Session) -> Goal:
    """Accept Home after duplicate Stop requests."""
    commands, *_ = run
    commands.toggle("home")
    commands.stop()
    commands.stop()
    return _accept(run)


@pytest.mark.parametrize("deferred", [False, True])
def test_each_refusal_delays_the_next_attempt_after_late_acceptance(
    *, deferred: bool
) -> None:
    """Measure each retry from the preceding cancellation attempt."""
    run = _session(deferred=deferred)
    goal = late(run)
    counts = []
    for start in (0, 250):
        refuse(goal)
        advance(run, (start + 249) * 1_000_000)
        counts.append(len(goal.cancellations))
        advance(run, (start + 250) * 1_000_000)
        counts.append(len(goal.cancellations))
    assert_that(
        counts,
        equal_to([1, 2, 2, 3]),
        "Home did not space repeated cancellation attempts by 250 ms",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_an_old_refusal_cannot_interrupt_a_new_cancellation(
    *, deferred: bool
) -> None:
    """Finish one trip while its cancellation is still pending."""
    run = _session(deferred=deferred)
    commands, *_ = run
    first = cancel(run)
    _finish(first)
    _tick(run)
    second = cancel(run)
    refuse(first)
    advance(run, 250_000_000)
    assert_that(
        (len(second.cancellations), commands.status().trip),
        equal_to((1, "canceling")),
        "an earlier refusal did not leave the current cancellation intact",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_home_retries_a_refused_stop_while_holding_zero(
    *, deferred: bool
) -> None:
    """Retain Stop through refusal, retry and a delayed response."""
    stops: list[float] = []
    run = _session(
        deferred=deferred, stop=lambda: stops.append(time.monotonic())
    )
    goal = stopped(run)
    stops.clear()
    advance(run, 249_999_999)
    waiting = len(goal.cancellations)
    advance(run, 250_000_000)
    advance(run, 500_000_000)
    assert_that(
        (waiting, len(goal.cancellations), len(stops)),
        equal_to((1, 2, 3)),
        "Home did not retry once while holding zero for every update",
    )


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("event", ["stop", "stale"])
def test_home_cannot_retry_early_or_after_completion(
    event: str, *, deferred: bool
) -> None:
    """Keep the deadline even when Stop is repeated or the map is lost."""
    run = _session(deferred=deferred)
    commands, _, _, events, _ = run
    goal = stopped(run)
    events.dispatch()
    _resume(run, event)
    _tick(run)
    _finish(goal)
    advance(run, 500_000_000)
    assert_that(
        (len(goal.cancellations), commands.released()),
        equal_to((1, True)),
        "Home did not respect the retry delay or release the completed goal",
    )


def test_a_replayed_refusal_cannot_overlap_a_home_retry() -> None:
    """Reject duplicate responses for an earlier cancellation attempt."""
    callbacks: queue.SimpleQueue[Callable[[], None]] = queue.SimpleQueue()
    run = simulation((_node(), Deferred(callbacks)), [], deferred=True)
    goal = stopped(run)
    refusal = callbacks.get_nowait()
    refusal()
    advance(run, 250_000_000)
    refusal()
    advance(run, 500_000_000)
    assert_that(
        len(goal.cancellations),
        equal_to(2),
        "Home did not keep one cancellation in flight after a replay",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_a_late_cancel_response_cannot_interrupt_the_resumed_goal(
    *, deferred: bool
) -> None:
    """Ignore a rejected cancellation for an old goal."""
    run = _session(deferred=deferred)
    first = _interrupt(run)
    _finish(first)
    _resume(run, "ready")
    _tick(run)
    second = _accept(run)
    refuse(first)
    advance(run, 500_000_000)
    assert_that(
        (len(second.cancellations), run[0].released(), run[0].status().trip),
        equal_to((0, False, "returning")),
        "Home did not keep the resumed goal active after a late refusal",
    )


def test_stopping_home_keeps_manual_zero_until_nav2_releases_the_goal() -> None:
    """Hold zero until the robot acknowledges the stop."""
    stops: list[float] = []
    commands, endpoint, _, _, _ = _session(
        deferred=False, stop=lambda: stops.append(time.monotonic())
    )
    commands.toggle("home")
    _acknowledge(endpoint)
    commands.stop()
    stops.clear()
    commands.update()
    assert_that(
        len(stops),
        equal_to(1),
        "the robot did not hold zero during cancellation",
    )


def _pose(tick: int) -> PoseStamped:
    pose = PoseStamped()
    pose.header.stamp = Time(seconds=12, nanoseconds=(tick + 1) * 50_000_000).to_msg()
    return pose


@pytest.mark.parametrize("deferred", [False, True])
def test_an_old_goal_cannot_cancel_search_before_a_fresh_sighting(
    *, deferred: bool
) -> None:
    run = _session(deferred=deferred)
    _, endpoint, callbacks, _, _ = run
    search = _search(run)
    callbacks["/follow/search_goal"](_pose(11))
    callbacks["/goal_update"](_pose(9))
    _tick(run)
    delayed = len(search.cancellations)
    callbacks["/goal_update"](_pose(12))
    _tick(run)
    _finish(search)
    _tick(run)
    assert_that(
        (delayed, len(search.cancellations), endpoint.goals),
        equal_to((0, 1, ["", "search.xml", ""])),
        "a delayed goal canceled Search or the new sighting did not resume Follow",
    )


def test_home_status_is_available_without_a_panel() -> None:
    commands, _, _, _, _ = _session(deferred=False)
    commands.toggle("home")
    status = commands.status()
    assert_that(
        (status.home.busy(), status.pursuit.requested()),
        equal_to((True, False)),
        "navigation did not expose the active Home request",
    )


@pytest.mark.parametrize("status", [GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_SUCCEEDED])
def test_completed_search_waits_for_a_different_viewpoint(status: int) -> None:
    run = _session(deferred=False)
    _, endpoint, callbacks, _, _ = run
    search = _search(run)
    callbacks["/follow/search_goal"](_pose(1))
    _finish(search, status)
    callbacks["/follow/search_goal"](_pose(0))
    callbacks["/follow/search_goal"](_pose(2))
    waiting = list(endpoint.goals)
    alternate = _pose(3)
    alternate.pose.position.x = 0.4
    callbacks["/follow/search_goal"](alternate)
    assert_that(
        (waiting, endpoint.goals),
        equal_to((["", "search.xml"], ["", "search.xml", "search.xml"])),
        "navigation repeated a failed viewpoint or ignored its replacement",
    )


@pytest.mark.parametrize("deferred", [True, False])
def test_expired_search_cannot_restart_from_a_delayed_viewpoint(
    robot: Node, *, deferred: bool
) -> None:
    run = _session(deferred=deferred, create=lambda: robot)
    commands, endpoint, callbacks, _, _ = run
    search = _search(run)
    callbacks["/follow/search_goal"](_pose(2))
    callbacks["/follow/expired"](expiry(robot, _pose(0)))
    callbacks["/follow/search_goal"](_pose(4))
    _tick(run)
    _finish(search)
    _tick(run)
    assert_that(
        (commands.released(), len(search.cancellations), endpoint.goals),
        equal_to((True, 1, ["", "search.xml"])),
        "a delayed viewpoint relaunched an expired search",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_a_delayed_stale_status_cannot_cancel_a_fresh_goal(*, deferred: bool) -> None:
    run = _session(deferred=deferred)
    commands, endpoint, callbacks, _, _ = run
    callbacks["/clock"](SimpleNamespace(clock=_pose(17).header.stamp))
    commands.toggle("follow")
    callbacks["/goal_update"](_pose(17))
    _tick(run)
    goal = _accept(run)
    callbacks["/clock"](SimpleNamespace(clock=Time(seconds=13).to_msg()))
    callbacks["/target/status"](String(data="stale"))
    callbacks["/target/status"](String(data="stale"))
    _tick(run)
    paused = len(goal.cancellations)
    callbacks["/clock"](SimpleNamespace(clock=Time(seconds=14).to_msg()))
    _tick(run)
    _tick(run)
    _finish(goal)
    callbacks["/goal_update"](_pose(17))
    _tick(run)
    assert_that(
        (paused, len(goal.cancellations), endpoint.goals),
        equal_to((0, 1, [""])),
        "Follow did not cancel exactly once after the observation expired",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_stale_status_cancels_an_expired_goal_without_polling(*, deferred: bool) -> None:
    run = _session(deferred=deferred)
    _, _, callbacks, events, _ = run
    _follow(run)
    goal = _accept(run)
    callbacks["/clock"](SimpleNamespace(clock=Time(seconds=14).to_msg()))
    callbacks["/target/status"](String(data="stale"))
    events.dispatch()
    assert_that(
        len(goal.cancellations),
        equal_to(1),
        "a stale diagnostic did not cancel an expired observation",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_a_late_result_cannot_block_the_replacement_viewpoint(
    *, deferred: bool
) -> None:
    run = _session(deferred=deferred)
    _, endpoint, callbacks, _, _ = run
    search = _search(run)
    alternate = _pose(7)
    alternate.pose.position.x = 0.57
    callbacks["/follow/search_goal"](alternate)
    _finish(search, GoalStatus.STATUS_ABORTED)
    _tick(run)
    assert_that(
        endpoint.goals,
        equal_to(["", "search.xml", "search.xml"]),
        "Search did not start the replacement after the old result",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_follow_restart_waits_for_the_withdrawn_goal_to_finish(
    *, deferred: bool
) -> None:
    run = _session(deferred=deferred)
    commands, endpoint, callbacks, _, _ = run
    _follow(run)
    commands.stop()
    commands.toggle("follow")
    callbacks["/goal_update"](_pose(15))
    _tick(run)
    previous = _accept(run)
    waiting = list(endpoint.goals)
    _finish(previous)
    _tick(run)
    current = _accept(run)
    previous.cancellations[0].set_result(CancelGoal.Response())
    _tick(run)
    assert_that(
        (waiting, len(previous.cancellations), endpoint.goals, current.cancellations),
        equal_to(([""], 1, ["", ""], [])),
        "Follow did not wait for the previous goal or keep its replacement",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_rejection_cannot_resubmit_the_same_request_immediately(
    *, deferred: bool
) -> None:
    run = _session(deferred=deferred)
    commands, endpoint, _, _, _ = run
    _follow(run)
    reject(run)
    commands.stop()
    assert_that(
        (endpoint.goals, commands.released()),
        equal_to(([""], True)),
        "Follow did not release a rejected request without retrying",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_rejection_cannot_block_a_newer_viewpoint(*, deferred: bool) -> None:
    """Continue with the different position already waiting for Nav2."""
    run = _session(deferred=deferred)
    _, endpoint, callbacks, _, _ = run
    _follow(run)
    pursuit = _accept(run)
    callbacks["/follow/search_goal"](_pose(2))
    _tick(run)
    _finish(pursuit)
    _tick(run)
    alternative = _pose(7)
    alternative.pose.position.x = 0.53
    callbacks["/follow/search_goal"](alternative)
    reject(run)
    assert_that(
        endpoint.goals,
        equal_to(["", "search.xml", "search.xml"]),
        "Search did not start the replacement after rejection",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_rejection_reports_the_viewpoint_and_waits_for_a_replacement(
    *, deferred: bool
) -> None:
    """Notify the planner before it can offer a different position."""
    node = _node()
    reports: list[PoseStamped] = []
    node.create_subscription(
        PoseStamped, "/follow/failed_viewpoint", reports.append, 1
    )
    positions: list[float] = []
    events = Deferred(queue.SimpleQueue())
    replace(simulation((node, events), positions, deferred=deferred))
    _spin(node, reports)
    assert_that(
        (reports, positions),
        equal_to(([_pose(0)], [0.0, 0.0, 0.53])),
        "Search did not report the failed pose or wait for its replacement",
    )


def replace(run: Session) -> None:
    """Replay the cached position before offering an alternative."""
    seek(run)
    reject(run)
    offer = run[2]["/follow/search_goal"]
    for tick in range(1, 16):
        offer(_pose(tick))
        _tick(run)
    alternative = _pose(16)
    alternative.pose.position.x = 0.53
    offer(alternative)
    _tick(run)


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("age", [500_000_000, -10_000_000])
def test_search_expiry_cannot_interrupt_a_fresh_reacquisition(
    age: int, robot: Node, *, deferred: bool
) -> None:
    run = _session(deferred=deferred, create=lambda: robot)
    commands, endpoint, callbacks, _, _ = run
    search = _search(run)
    sighting = PoseStamped()
    sighting.header.stamp = Time(nanoseconds=13_000_000_000 - age).to_msg()
    callbacks["/goal_update"](sighting)
    callbacks["/follow/expired"](expiry(robot, _pose(0)))
    _tick(run)
    _finish(search)
    _tick(run)
    assert_that(
        (commands.status().pursuit.requested(), endpoint.goals),
        equal_to((True, ["", "search.xml", ""])),
        "Follow did not resume after a fresh sighting and a delayed Search expiry",
    )


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("tick", [0, 4], ids=["1s", "0.8s"])
def test_expiry_before_the_first_map_cannot_leave_follow_requested(
    tick: int, robot: Node, *, deferred: bool
) -> None:
    run = _session(deferred=deferred, create=lambda: robot)
    commands, _, callbacks, _, _ = run
    _follow(run, tick)
    pursuit = _accept(run)
    callbacks["/clock"](
        SimpleNamespace(clock=Time(seconds=13, nanoseconds=50_000_000).to_msg())
    )
    event = expiry(robot, _pose(tick))
    callbacks["/follow/expired"](event)
    callbacks["/follow/expired"](event)
    _tick(run)
    _finish(pursuit)
    _tick(run)
    assert_that(
        (commands.released(), len(pursuit.cancellations)),
        equal_to((True, 1)),
        "Follow did not honor Search expiry before its next clock update",
    )


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize(
    ("status", "event"),
    [(GoalStatus.STATUS_SUCCEEDED, "inspected"), (GoalStatus.STATUS_ABORTED, "blocked")],
)
def test_a_viewpoint_completed_during_cancellation_cannot_restart(
    status: int, event: str, *, deferred: bool
) -> None:
    run = _session(deferred=deferred)
    commands, endpoint, callbacks, _, _ = run
    search = _search(run)
    callbacks["/target/status"](String(data="detected"))
    callbacks["/follow/search_goal"](_pose(7))
    _tick(run)
    _finish(search, status)
    _tick(run)
    assert_that(
        (len(search.cancellations), commands.status().target, endpoint.goals),
        equal_to((1, event, ["", "search.xml"])),
        "Search did not report the completed viewpoint exactly once",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_a_refused_cancellation_retries_on_update_without_new_sightings(
    *, deferred: bool
) -> None:
    run = _session(deferred=deferred)
    _, _, callbacks, events, _ = run
    _follow(run)
    previous = _accept(run)
    callbacks["/clock"](SimpleNamespace(clock=Time(seconds=14).to_msg()))
    _tick(run)
    previous.cancellations[0].set_result(CancelGoal.Response())
    events.dispatch()
    immediate = len(previous.cancellations)
    _tick(run)
    _tick(run)
    _finish(previous)
    callbacks["/goal_update"](_pose(39))
    _tick(run)
    current = _accept(run)
    previous.cancellations[-1].set_result(CancelGoal.Response())
    _tick(run)
    assert_that(
        (immediate, len(previous.cancellations), current.cancellations),
        equal_to((1, 2, [])),
        "Follow did not retry once against the expired goal alone",
    )


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("restart", [False, True])
def test_old_expiry_cannot_interrupt_a_later_sighting(
    robot: Node, *, deferred: bool, restart: bool
) -> None:
    """Deliver the old expiry 600 ms after a newer direct sighting."""
    run = _session(deferred=deferred, create=lambda: robot)
    commands, _, callbacks, _, _ = run
    tick = 7 if restart else 0
    _follow(run, tick)
    delayed = expiry(robot, _pose(tick))
    goal = replacement(run, restart=restart)
    callbacks["/follow/expired"](delayed)
    _tick(run)
    assert_that(
        (commands.status().pursuit.requested(), goal.cancellations),
        equal_to((True, [])),
        "Follow did not preserve the newer goal after delayed expiry",
    )


def replacement(run: Session, *, restart: bool) -> Goal:
    """Start a direct goal in the same or a new Follow request."""
    commands, _, callbacks, _, _ = run
    if restart:
        commands.stop()
        commands.toggle("follow")
    callbacks["/goal_update"](_pose(7))
    goal = _accept(run)
    if restart:
        _finish(goal)
        _tick(run)
        return _accept(run)
    return goal


@pytest.mark.parametrize("deferred", [False, True])
def test_expiry_without_a_direct_goal_releases_follow(
    robot: Node, *, deferred: bool
) -> None:
    """Accept the planner's evidence even before a map permits a goal."""
    run = _session(deferred=deferred, create=lambda: robot)
    commands, _, callbacks, _, _ = run
    commands.toggle("follow")
    callbacks["/follow/expired"](expiry(robot, _pose(8)))
    _tick(run)
    assert_that(
        (commands.released(), commands.status().target),
        equal_to((True, "expired")),
        "Follow did not release the request without a map",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_superseded_expiry_rearms_the_current_deadline(
    robot: Node, *, deferred: bool
) -> None:
    """Restart the planner from the newer sighting in the same request."""
    run = _session(deferred=deferred, create=lambda: robot)
    _, _, callbacks, _, _ = run
    _follow(run)
    newer = expiry(robot, _pose(7))
    delayed = expiry(robot, _pose(0))
    for tick in (7, 8):
        callbacks["/goal_update"](_pose(tick))
        callbacks["/follow/expired"](delayed)
        _tick(run)
    assert_that(
        session(robot),
        equal_to(newer),
        "Follow did not rearm the planner for the new observation",
    )


def test_navigation_obeys_the_decision_and_reports_the_same_status(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Hold the robot using only the coordination contract."""
    monkeypatch.setattr(
        "robocell_sim.ros.implementations.command.navigation.Trip", Held
    )
    stops: list[bool] = []
    commands, *_ = _session(deferred=False, stop=lambda: stops.append(True))
    assert_that(
        (bool(stops), commands.status().trip, commands.available()),
        equal_to((True, "paused", True)),
        "Navigation did not hold and report the assigned pause",
    )


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize(
    ("age", "goals"),
    [
        (-10_000_001, []),
        (-10_000_000, [""]),
        (999_999_999, [""]),
        (1_000_000_000, []),
    ],
)
def test_follow_uses_the_goal_lifetime_at_dispatch(
    age: int, goals: list[str], *, deferred: bool
) -> None:
    """An existing goal remains eligible for less than one second."""
    run = _session(deferred=deferred)
    commands, endpoint, callbacks, _, _ = run
    commands.toggle("follow")
    sighting = PoseStamped()
    sighting.header.stamp = Time(nanoseconds=13_000_000_000 - age).to_msg()
    callbacks["/goal_update"](sighting)
    _tick(run)
    assert_that(
        endpoint.goals,
        equal_to(goals),
        "Follow did not apply the clock skew and goal lifetime",
    )
