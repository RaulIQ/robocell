"""The control panel and experiments share one navigation lifecycle."""

import dataclasses
import json
import math
import queue
import time
from collections.abc import Callable, Sequence
from functools import partial
from itertools import pairwise
from types import SimpleNamespace

import pytest
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from hamcrest import assert_that, contains_exactly, equal_to, less_than
from nav2_msgs.action import NavigateToPose, Spin
from rclpy.action.server import ActionServer, ServerGoalHandle
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future
from rclpy.time import Time
from robocell_sim.display.implementations.control.deferred import Deferred
from robocell_sim.ros.implementations.command.navigation import (
    Controls,
    Nav2,
    Shutdown,
    Trace,
)
from robocell_sim.ros.interfaces.follow_request import String
from robocell_sim.ros.interfaces.navigation import Mode, Navigation
from robocell_sim.ros.messages import (
    Bool,
    GoalInfo,
    OccupancyGrid,
    Odometry,
    PoseStamped,
)

from test.held import Held
from test.navigation_session import (
    Goal,
    Nav2Stub,
    Session,
    accept_goal,
    acknowledge,
    advance_clock,
    begin_follow,
    connected,
    created_node,
    expiry,
    finish_goal,
    mapped_buffer,
    session,
    simulated,
    simulation,
    stamped_pose,
)
from test.spin_stub import SpinStub


def started_session(
    *,
    deferred: bool,
    stop: Callable[[], None] = lambda: None,
    create: Callable[[], Node] = created_node,
) -> Session:
    """Start an isolated navigation session."""
    return simulation(
        (create(), Deferred(queue.SimpleQueue())),
        [],
        deferred=deferred,
        stop=stop,
    )


@pytest.fixture
def robot() -> Node:
    """Provide an isolated node for observing the client's request."""
    return created_node()


def complete(run: Session, goal: Goal) -> None:
    """Deliver pending observations and then a terminal goal result."""
    advance_clock(run)
    finish_goal(goal)
    advance_clock(run)


def seek(run: Session) -> None:
    """Leave a viewpoint awaiting acceptance after losing the target."""
    _, endpoint, callbacks, _, _ = run
    begin_follow(run)
    pursuit = acknowledge(endpoint)
    advance_clock(run)
    callbacks["/target/status"](String(data="lost"))
    callbacks["/follow/search_goal"](stamped_pose(0))
    complete(run, pursuit)


def begin_search(run: Session) -> Goal:
    """Begin search."""
    seek(run)
    return acknowledge(run[1])


def reject(run: Session) -> None:
    """Decline the pending goal before acceptance."""
    run[1].reply(SimpleNamespace(accepted=False))
    advance_clock(run)


def interrupt_search(run: Session) -> Goal:
    """Interrupt search."""
    commands, _, callbacks, _, _ = run
    commands.toggle("home")
    goal = accept_goal(run)
    callbacks["/localization/recovery"](String(data="recovering"))
    advance_clock(run)
    return goal


def resume(run: Session, outcome: str) -> None:
    """Apply the chosen outcome before resuming the interrupted trip."""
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
    run = started_session(
        deferred=deferred, stop=lambda: stops.append(time.monotonic())
    )
    immediate, goal = withdraw_pending(run, stops)
    held = held_stop(run, stops)
    finish_goal(goal)
    run[2]["/goal_update"](stamped_pose(0))
    advance_clock(run)
    held_stop(run, stops)
    assert_that(
        (immediate, held, stops, len(goal[1]), run[1].goals()),
        equal_to((True, True, [], 1, [""])),
        "Stop did not hold zero for the lifetime of the canceled Follow goal",
    )


def captured(milliseconds: int, position: float) -> PoseStamped:
    """Distinguish observations published between navigation ticks."""
    pose = PoseStamped()
    pose.header.stamp = Time(
        seconds=12, nanoseconds=milliseconds * 1_000_000
    ).to_msg()
    pose.pose.position.x = position
    return pose


def reacquire(run: Session, order: str) -> Goal:
    """Replay the same camera and Search publications in delivery order."""
    callbacks = run[2]
    search = begin_search(run)
    for event in order.split():
        if event == "view":
            callbacks["/follow/search_goal"](captured(980, 1.37))
        elif event == "detected":
            callbacks["/target/status"](String(data="detected"))
        else:
            callbacks["/goal_update"](captured(960, 0.83))
    complete(run, search)
    return search


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize(
    "order",
    [
        "view detected goal",
        "view goal detected",
        "detected view goal",
        "detected goal view",
        "goal detected view",
        "goal view detected",
    ],
)
def test_a_later_search_publication_cannot_hide_a_fresh_capture(
    order: str, robot: Node, *, deferred: bool
) -> None:
    """Resume Follow with the first camera goal after losing the cube."""
    positions: list[float] = []
    run = simulation(
        (robot, Deferred(queue.SimpleQueue())),
        positions,
        stop=lambda: None,
        deferred=deferred,
    )
    search = reacquire(run, order)
    assert_that(
        (len(search[1]), run[1].goals(), positions),
        equal_to((1, ["", "search.xml", ""], [0.0, 0.0, 0.83])),
        "Follow did not resume with the 40 ms old capture",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_detection_before_the_first_viewpoint_still_confirms_the_capture(
    *, deferred: bool
) -> None:
    """Keep detection through a viewpoint arriving before the camera goal."""
    run = started_session(deferred=deferred)
    begin_follow(run)
    pursuit = accept_goal(run)
    run[2]["/target/status"](String(data="lost"))
    run[2]["/target/status"](String(data="detected"))
    run[2]["/follow/search_goal"](captured(980, 1.37))
    run[2]["/goal_update"](captured(960, 0.83))
    complete(run, pursuit)
    assert_that(
        run[1].goals(),
        equal_to(["", ""]),
        "Follow did not retain detection during the initial cancellation",
    )


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize(
    ("elapsed", "goals"),
    [
        (959_999_999, ["", "search.xml", ""]),
        (960_000_000, ["", "search.xml"]),
    ],
)
def test_a_buffered_capture_expires_at_its_original_deadline(
    elapsed: int, goals: list[str], *, deferred: bool
) -> None:
    """Age the buffered camera pose while its detection is delayed."""
    run = started_session(deferred=deferred)
    search = begin_search(run)
    run[2]["/follow/search_goal"](captured(980, 1.37))
    run[2]["/goal_update"](captured(960, 0.83))
    advance(run, elapsed)
    run[2]["/target/status"](String(data="detected"))
    complete(run, search)
    assert_that(
        run[1].goals(),
        equal_to(goals),
        "The buffered goal did not retain the camera capture time",
    )


def lose_again(run: Session, order: str) -> None:
    """Lose the reacquired cube before older messages catch up."""
    reacquire(run, order)
    pursuit = accept_goal(run)
    run[2]["/target/status"](String(data="lost"))
    for capture, publication in ((950, 970), (960, 980)):
        run[2]["/goal_update"](captured(capture, 1.03))
        run[2]["/follow/search_goal"](captured(publication, 1.17))
    complete(run, pursuit)
    run[2]["/follow/search_goal"](captured(995, 1.41))
    advance_clock(run)


def duplicate(run: Session, event: GoalInfo) -> None:
    """Replay the same planner expiry before the next update."""
    run[2]["/follow/expired"](event)
    run[2]["/follow/expired"](event)
    advance_clock(run)


@pytest.mark.parametrize("deferred", [False, True])
def test_another_loss_preserves_both_observation_orders(
    robot: Node, *, deferred: bool
) -> None:
    """Reject old captures and viewpoints before seeking a new position."""
    positions: list[float] = []
    run = simulation(
        (robot, Deferred(queue.SimpleQueue())),
        positions,
        stop=lambda: None,
        deferred=deferred,
    )
    lose_again(run, "view detected goal")
    assert_that(
        (run[1].goals(), positions),
        equal_to(
            (["", "search.xml", "", "search.xml"], [0.0, 0.0, 0.83, 1.41])
        ),
        "Search did not wait for a new viewpoint after the next loss",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_only_the_reacquired_capture_can_expire_the_next_search(
    robot: Node, *, deferred: bool
) -> None:
    """Keep the request and its capture deadline through another Search."""
    run = started_session(deferred=deferred, create=lambda: robot)
    lose_again(run, "view goal detected")
    search = accept_goal(run)
    current = expiry(robot, captured(960, 0.83))
    duplicate(run, expiry(robot, stamped_pose(0)))
    renewed = session(robot)
    duplicate(run, current)
    complete(run, search)
    assert_that(
        (
            renewed,
            len(search[1]),
            run[0].status().released(),
            run[1].goals(),
        ),
        equal_to((current, 1, True, ["", "search.xml", "", "search.xml"])),
        "Search did not expire once at the last direct capture",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_an_old_viewpoint_cannot_replace_the_reacquired_cube(
    *, deferred: bool
) -> None:
    """Receive a delayed Search message after the new camera observation."""
    run = started_session(deferred=deferred)
    _, endpoint, callbacks, _, _ = run
    search = begin_search(run)
    callbacks["/goal_update"](stamped_pose(13))
    callbacks["/follow/search_goal"](stamped_pose(12))
    complete(run, search)
    assert_that(
        (len(search[1]), endpoint.goals()),
        equal_to((1, ["", "search.xml", ""])),
        "the newer Follow goal did not survive a late viewpoint",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_home_waits_for_follow_acceptance_and_completion(
    *, deferred: bool
) -> None:
    """Hand off only after the delayed Follow goal has ended."""
    run = started_session(deferred=deferred)
    commands, endpoint, _, _, _ = run
    begin_follow(run)
    commands.toggle("home")
    goal = accept_goal(run)
    waiting = list(endpoint.goals())
    finish_goal(goal)
    advance_clock(run)
    assert_that(
        (waiting, len(goal[1]), endpoint.goals()),
        equal_to(([""], 1, ["", "home.xml"])),
        "Home did not wait for Follow to end",
    )


def recovering(run: Session) -> Goal:
    """Interrupt a handover while Follow cancellation is refused."""
    begin_follow(run)
    run[0].toggle("home")
    goal = accept_goal(run)
    refuse(goal)
    run[2]["/localization/recovery"](String(data="recovering"))
    advance_clock(run)
    return goal


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("first", ["ready", "result"])
def test_home_waits_for_both_follow_release_and_recovery(
    first: str, *, deferred: bool
) -> None:
    """Deliver localization and the Follow result in either order."""
    run = started_session(deferred=deferred)
    steps = partial(resume, run, "ready"), partial(finish_goal, recovering(run))
    before, after = steps if first == "ready" else reversed(steps)
    before()
    advance_clock(run)
    waiting = run[1].goals()
    after()
    advance_clock(run)
    assert_that(
        (waiting, run[1].goals()),
        equal_to(([""], ["", "home.xml"])),
        "Home did not wait for both localization and the Follow result",
    )


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("outcome", ["ready", "failed", "stale", "stop"])
def test_only_successful_recovery_repeats_home(
    outcome: str, *, deferred: bool
) -> None:
    """Resume once unless the map or request became invalid."""
    run = started_session(deferred=deferred)
    commands, endpoint, _, _, _ = run
    goal = interrupt_search(run)
    resume(run, outcome)
    finish_goal(goal)
    advance_clock(run)
    advance_clock(run)
    assert_that(
        (
            len(goal[1]),
            endpoint.goals(),
            commands.status().released(),
        ),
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
    run = started_session(deferred=deferred)
    commands, endpoint, callbacks, _, _ = run
    commands.toggle("home")
    commands.stop()
    goal = accept_goal(run)
    finish_goal(goal)
    callbacks["/goal_update"](stamped_pose(0))
    advance_clock(run)
    assert_that(
        (
            len(goal[1]),
            endpoint.goals(),
            commands.status().released(),
        ),
        equal_to((1, ["home.xml"], True)),
        "Stop did not cancel pending Home or a late sighting restarted motion",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_home_cancels_the_search_viewpoint_before_taking_over(
    *, deferred: bool
) -> None:
    """Wait for the Search result before starting Home."""
    run = started_session(deferred=deferred)
    commands, endpoint, _, _, _ = run
    search = begin_search(run)
    advance_clock(run)
    commands.toggle("home")
    waiting = list(endpoint.goals())
    finish_goal(search)
    advance_clock(run)
    assert_that(
        (waiting, len(search[1]), endpoint.goals()),
        equal_to((["", "search.xml"], 1, ["", "search.xml", "home.xml"])),
        "Home did not wait for the Search viewpoint to finish",
    )


def test_follow_cannot_interrupt_home() -> None:
    """Keep target sightings from taking back control during Home."""
    run = started_session(deferred=False)
    commands, endpoint, _, _, _ = run
    commands.toggle("home")
    goal = acknowledge(endpoint)
    begin_follow(run)
    assert_that(
        (len(goal[1]), endpoint.goals()),
        equal_to((0, ["home.xml"])),
        "Follow did not wait for Home to finish",
    )


def test_shutdown_catches_acceptance_already_queued_on_the_panel() -> None:
    """Process acceptance while the panel closes."""
    commands, endpoint, _, events, _ = started_session(deferred=True)
    commands.toggle("home")
    goal = acknowledge(endpoint)
    finish_goal(goal)
    Shutdown(commands, events.dispatch, Nav2(created_node()).inhibit())()
    assert_that(
        (len(goal[1]), commands.status().released()),
        equal_to((1, True)),
        "closing the panel did not cancel its pending goal",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_shutdown_holds_stop_through_late_follow_acceptance_and_result(
    *, deferred: bool
) -> None:
    """Keep refreshing zero on both sides of late acceptance."""
    stops: list[float] = []
    run = started_session(
        deferred=deferred, stop=lambda: stops.append(time.monotonic())
    )
    commands, endpoint, _, events, _ = run
    begin_follow(run)
    goal = acknowledge(endpoint)
    pause = [lambda: None] * 31
    ticks: list[Callable[[], None]] = [
        *pause,
        events.dispatch,
        *pause,
        partial(finish_goal, goal),
        events.dispatch,
    ]
    Shutdown(
        commands,
        partial(next, (tick() for tick in ticks)),
        Nav2(created_node()).inhibit(),
    )()
    assert_that(
        (
            len(goal[1]),
            commands.status().released(),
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
    commands, endpoint, _, events, _ = started_session(
        deferred=False, stop=lambda: stops.append(time.monotonic())
    )
    commands.toggle("home")
    acknowledge(endpoint)
    stops.clear()
    Shutdown(commands, events.dispatch, Nav2(created_node()).inhibit())()
    stops.append(time.monotonic())
    assert_that(
        (
            commands.status().released(),
            stops[-1] - stops[0],
            max(end - start for start, end in pairwise(stops)),
        ),
        contains_exactly(equal_to(obj=False), less_than(1.5), less_than(0.25)),
        "shutdown did not hold Stop during a bounded wait for Home",
    )


def test_shutdown_locks_nav2_if_acceptance_never_arrives() -> None:
    """Leave a non-expiring inhibit at the mux when the panel exits."""
    node = created_node()
    locks: list[Bool] = []
    node.create_subscription(Bool, "/navigation/inhibit", locks.append, 1)
    commands, _, _, events, _ = started_session(deferred=True)
    commands.toggle("home")
    Shutdown(commands, events.dispatch, Nav2(node).inhibit())()
    spin(node, locks)
    assert_that(
        locks,
        equal_to([Bool(data=True)]),
        "shutdown did not leave the pending Home goal inhibited",
    )


def serve(node: Node, frames: list[str]) -> ActionServer:
    """Complete each navigation goal and record its requested frame."""

    def execute(goal: ServerGoalHandle) -> NavigateToPose.Result:
        frames.append(goal.request.pose.header.frame_id)
        goal.succeed()
        return NavigateToPose.Result()

    return ActionServer(node, NavigateToPose, "/navigate_to_pose", execute)


def begin_home(node: Node, outcomes: list[int]) -> Navigation:
    """Send a Home request to the test action server."""
    action = Nav2(node).client()
    action.wait_for_server(timeout_sec=2.0)
    commands = Nav2(node).navigation(
        action,
        Controls(
            lambda: None,
            lambda callback: callback,
        ),
        mapping=(mapped_buffer(node),),
        trace=Trace(_completed=(outcomes.append,)),
    )
    commands.toggle("home")
    return commands


def spin(node: Node, outcomes: Sequence[object]) -> None:
    """Process callbacks until the first outcome or the deadline."""
    executor = SingleThreadedExecutor(context=node.context)
    executor.add_node(node)
    deadline = time.monotonic() + 3.0
    while not outcomes and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)


def test_home_reaches_a_ros_action_server_without_the_panel() -> None:
    """Exercise a complete action over ROS with a bounded wait."""
    node = created_node()
    outcomes: list[int] = []
    frames: list[str] = []
    server = serve(node, frames)
    commands = begin_home(node, outcomes)
    spin(node, outcomes)
    server.destroy()
    assert_that(
        (frames, outcomes, commands.status().released()),
        equal_to((["map"], [GoalStatus.STATUS_SUCCEEDED], True)),
        "Home did not finish through the ROS action endpoint",
    )


def test_invalid_recovery_status_cannot_impersonate_an_action_result() -> None:
    """Treat an unknown localization state as failed recovery."""
    commands, endpoint, callbacks, _, _ = started_session(deferred=False)
    commands.toggle("home")
    goal = acknowledge(endpoint)
    callbacks["/localization/recovery"](String(data="finished"))
    assert_that(
        (commands.status().released(), len(goal[1])),
        equal_to((False, 1)),
        "Home did not retain control after an invalid status",
    )


@pytest.mark.parametrize("response", ["acceptance", "result"])
def test_a_replayed_home_callback_cannot_release_another_trip(
    response: str,
) -> None:
    """A replayed home callback cannot release another trip."""
    callbacks: queue.SimpleQueue[Callable[[], None]] = queue.SimpleQueue()
    events = Deferred(callbacks)
    goals: list[str] = []
    endpoint = Nav2Stub(goals.append, goals.copy, list[float]().append)
    commands = home_client(endpoint, events)
    first, repeat = record_home(commands, endpoint, callbacks, response)
    second = replay_home(commands, endpoint, events, repeat)
    assert_that(
        (len(first[1]), len(second[1])),
        equal_to((0, 1)),
        "a repeated Home callback did not leave the current goal intact",
    )


def refuse(goal: Goal) -> None:
    """Deny the last request to cancel this goal."""
    goal[1][-1].set_result(CancelGoal.Response())


def cancel(run: Session) -> Goal:
    """Stop an active Home goal before receiving a response."""
    commands, *_ = run
    commands.toggle("home")
    goal = accept_goal(run)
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
    advance_clock(run)


@pytest.mark.parametrize("deferred", [False, True])
def test_each_refusal_delays_the_next_attempt_after_late_acceptance(
    *, deferred: bool
) -> None:
    """Measure each retry from the preceding cancellation attempt."""
    run = started_session(deferred=deferred)
    goal = withdraw(run, "home")
    counts = []
    for start in (0, 250):
        refuse(goal)
        advance(run, (start + 249) * 1_000_000)
        counts.append(len(goal[1]))
        advance(run, (start + 250) * 1_000_000)
        counts.append(len(goal[1]))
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
    run = started_session(deferred=deferred)
    commands, *_ = run
    first = cancel(run)
    finish_goal(first)
    advance_clock(run)
    second = cancel(run)
    refuse(first)
    advance(run, 250_000_000)
    assert_that(
        (len(second[1]), commands.status().returning()[1]),
        equal_to((1, "canceling")),
        "an earlier refusal did not leave the current cancellation intact",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_home_retries_a_refused_stop_while_holding_zero(
    *, deferred: bool
) -> None:
    """Retain Stop through refusal, retry and a delayed response."""
    stops: list[float] = []
    run = started_session(
        deferred=deferred, stop=lambda: stops.append(time.monotonic())
    )
    goal = stopped(run)
    stops.clear()
    advance(run, 249_999_999)
    waiting = len(goal[1])
    advance(run, 250_000_000)
    advance(run, 500_000_000)
    assert_that(
        (waiting, len(goal[1]), len(stops)),
        equal_to((1, 2, 3)),
        "Home did not retry once while holding zero for every update",
    )


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("event", ["stop", "stale"])
def test_home_cannot_retry_early_or_after_completion(
    event: str, *, deferred: bool
) -> None:
    """Keep the deadline even when Stop is repeated or the map is lost."""
    run = started_session(deferred=deferred)
    commands, _, _, events, _ = run
    goal = stopped(run)
    events.dispatch()
    resume(run, event)
    advance_clock(run)
    finish_goal(goal)
    advance(run, 500_000_000)
    assert_that(
        (len(goal[1]), commands.status().released()),
        equal_to((1, True)),
        "Home did not respect the retry delay or release the completed goal",
    )


def test_a_replayed_refusal_cannot_overlap_a_home_retry() -> None:
    """Reject duplicate responses for an earlier cancellation attempt."""
    callbacks: queue.SimpleQueue[Callable[[], None]] = queue.SimpleQueue()
    run = simulation(
        (created_node(), Deferred(callbacks)),
        [],
        stop=lambda: None,
        deferred=True,
    )
    goal = stopped(run)
    refusal = callbacks.get_nowait()
    refusal()
    advance(run, 250_000_000)
    refusal()
    advance(run, 500_000_000)
    assert_that(
        len(goal[1]),
        equal_to(2),
        "Home did not keep one cancellation in flight after a replay",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_a_late_cancel_response_cannot_interrupt_the_resumed_goal(
    *, deferred: bool
) -> None:
    """Ignore a rejected cancellation for an old goal."""
    run = started_session(deferred=deferred)
    first = interrupt_search(run)
    finish_goal(first)
    resume(run, "ready")
    advance_clock(run)
    second = accept_goal(run)
    refuse(first)
    advance(run, 500_000_000)
    assert_that(
        (
            len(second[1]),
            run[0].status().released(),
            run[0].status().returning()[1],
        ),
        equal_to((0, False, "returning")),
        "Home did not keep the resumed goal active after a late refusal",
    )


def test_stopping_home_keeps_manual_zero_until_nav2_releases_the_goal() -> None:
    """Hold zero until the robot acknowledges the stop."""
    stops: list[float] = []
    commands, endpoint, _, _, _ = started_session(
        deferred=False, stop=lambda: stops.append(time.monotonic())
    )
    commands.toggle("home")
    acknowledge(endpoint)
    commands.stop()
    stops.clear()
    commands.update()
    assert_that(
        len(stops),
        equal_to(1),
        "the robot did not hold zero during cancellation",
    )


def viewpoint(tick: int, position: float) -> PoseStamped:
    """Choose a different viewpoint at the given simulation tick."""
    pose = stamped_pose(tick)
    pose.pose.position.x = position
    return pose


@pytest.mark.parametrize("deferred", [False, True])
def test_an_old_goal_cannot_cancel_search_before_a_fresh_sighting(
    *, deferred: bool
) -> None:
    """An old goal cannot cancel search before a fresh sighting."""
    run = started_session(deferred=deferred)
    _, endpoint, callbacks, _, _ = run
    search = begin_search(run)
    replay(run)
    delayed = len(search[1])
    callbacks["/goal_update"](stamped_pose(12))
    complete(run, search)
    assert_that(
        (delayed, len(search[1]), endpoint.goals()),
        equal_to((0, 1, ["", "search.xml", ""])),
        "Search did not wait for a fresh target before resuming Follow",
    )


def test_home_status_is_available_without_a_panel() -> None:
    """Home status is available without a panel."""
    commands, _, _, _, _ = started_session(deferred=False)
    commands.toggle("home")
    status = commands.status()
    assert_that(
        (status.returning()[0].busy(), status.follow()[0].requested()),
        equal_to((True, False)),
        "navigation did not expose the active Home request",
    )


@pytest.mark.parametrize(
    "status", [GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_SUCCEEDED]
)
def test_completed_search_waits_for_a_different_viewpoint(status: int) -> None:
    """Completed search waits for a different viewpoint."""
    run = started_session(deferred=False)
    _, endpoint, callbacks, _, _ = run
    search = begin_search(run)
    callbacks["/follow/search_goal"](stamped_pose(1))
    finish_goal(search, status)
    for tick in (0, 2):
        callbacks["/follow/search_goal"](stamped_pose(tick))
    waiting = endpoint.goals()
    callbacks["/follow/search_goal"](viewpoint(3, 0.4))
    assert_that(
        (waiting, endpoint.goals()),
        equal_to((["", "search.xml"], ["", "search.xml", "search.xml"])),
        "navigation did not replace the failed viewpoint",
    )


@pytest.mark.parametrize("deferred", [True, False])
def test_expired_search_cannot_restart_from_a_delayed_viewpoint(
    robot: Node, *, deferred: bool
) -> None:
    """Expired search cannot restart from a delayed viewpoint."""
    run = started_session(deferred=deferred, create=lambda: robot)
    commands, endpoint, callbacks, _, _ = run
    search = begin_search(run)
    callbacks["/follow/search_goal"](stamped_pose(2))
    callbacks["/follow/expired"](expiry(robot, stamped_pose(0)))
    callbacks["/follow/search_goal"](stamped_pose(4))
    complete(run, search)
    assert_that(
        (
            commands.status().released(),
            len(search[1]),
            endpoint.goals(),
        ),
        equal_to((True, 1, ["", "search.xml"])),
        "the expired search did not ignore a late viewpoint",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_a_delayed_stale_status_cannot_cancel_a_fresh_goal(
    *, deferred: bool
) -> None:
    """A delayed stale status cannot cancel a fresh goal."""
    run = started_session(deferred=deferred)
    goal = stale(run)
    paused = len(goal[1])
    expire_goal(run, goal)
    assert_that(
        (paused, len(goal[1]), run[1].goals()),
        equal_to((0, 1, [""])),
        "Follow did not cancel exactly once after the observation expired",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_stale_status_cancels_an_expired_goal_without_polling(
    *, deferred: bool
) -> None:
    """Stale status cancels an expired goal without polling."""
    run = started_session(deferred=deferred)
    _, _, callbacks, events, _ = run
    begin_follow(run)
    goal = accept_goal(run)
    callbacks["/clock"](SimpleNamespace(clock=Time(seconds=14).to_msg()))
    callbacks["/target/status"](String(data="stale"))
    events.dispatch()
    assert_that(
        len(goal[1]),
        equal_to(1),
        "a stale diagnostic did not cancel an expired observation",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_a_late_result_cannot_block_the_replacement_viewpoint(
    *, deferred: bool
) -> None:
    """A late result cannot block the replacement viewpoint."""
    run = started_session(deferred=deferred)
    _, endpoint, callbacks, _, _ = run
    search = begin_search(run)
    callbacks["/follow/search_goal"](viewpoint(7, 0.57))
    finish_goal(search, GoalStatus.STATUS_ABORTED)
    advance_clock(run)
    assert_that(
        endpoint.goals(),
        equal_to(["", "search.xml", "search.xml"]),
        "Search did not start the replacement after the old result",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_follow_restart_waits_for_the_withdrawn_goal_to_finish(
    *, deferred: bool
) -> None:
    """Follow restart waits for the withdrawn goal to finish."""
    run = started_session(deferred=deferred)
    previous = restart_follow(run)
    waiting = run[1].goals()
    finish_goal(previous)
    advance_clock(run)
    current = accept_goal(run)
    previous[1][0].set_result(CancelGoal.Response())
    advance_clock(run)
    assert_that(
        (
            waiting,
            len(previous[1]),
            run[1].goals(),
            current[1],
        ),
        equal_to(([""], 1, ["", ""], [])),
        "Follow did not wait for the previous goal or keep its replacement",
    )


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize(
    ("mode", "tree"), [("home", "home.xml"), ("follow", "")]
)
def test_rejection_cannot_resubmit_the_same_request_immediately(
    mode: Mode, tree: str, *, deferred: bool
) -> None:
    """Rejection cannot resubmit the same request immediately."""
    run = started_session(deferred=deferred)
    commands, endpoint, _, _, _ = run
    submit(run, mode)
    reject(run)
    commands.stop()
    assert_that(
        (endpoint.goals(), commands.status().released()),
        equal_to(([tree], True)),
        "Nav2 did not release a rejected request without retrying",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_rejection_cannot_block_a_newer_viewpoint(*, deferred: bool) -> None:
    """Continue with the different position already waiting for Nav2."""
    run = started_session(deferred=deferred)
    _, endpoint, callbacks, _, _ = run
    pending_viewpoint(run)
    callbacks["/follow/search_goal"](viewpoint(7, 0.53))
    reject(run)
    assert_that(
        endpoint.goals(),
        equal_to(["", "search.xml", "search.xml"]),
        "Search did not start the replacement after rejection",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_rejection_reports_the_viewpoint_and_waits_for_a_replacement(
    *, deferred: bool
) -> None:
    """Notify the planner before it can offer a different position."""
    node = created_node()
    reports: list[PoseStamped] = []
    node.create_subscription(
        PoseStamped, "/follow/failed_viewpoint", reports.append, 1
    )
    positions: list[float] = []
    events = Deferred(queue.SimpleQueue())
    replace(
        simulation(
            (node, events), positions, stop=lambda: None, deferred=deferred
        )
    )
    spin(node, reports)
    assert_that(
        (reports, positions),
        equal_to(([stamped_pose(0)], [0.0, 0.0, 0.53])),
        "Search did not report the failed pose or wait for its replacement",
    )


def replace(run: Session) -> None:
    """Replay the cached position before offering an alternative."""
    seek(run)
    reject(run)
    offer = run[2]["/follow/search_goal"]
    for tick in range(1, 16):
        offer(stamped_pose(tick))
        advance_clock(run)
    offer(viewpoint(16, 0.53))
    advance_clock(run)


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("age", [500_000_000, -10_000_000])
def test_search_expiry_cannot_interrupt_a_fresh_reacquisition(
    age: int, robot: Node, *, deferred: bool
) -> None:
    """Search expiry cannot interrupt a fresh reacquisition."""
    run = started_session(deferred=deferred, create=lambda: robot)
    commands, endpoint, callbacks, _, _ = run
    search = begin_search(run)
    sighting = PoseStamped()
    sighting.header.stamp = Time(nanoseconds=13_000_000_000 - age).to_msg()
    callbacks["/goal_update"](sighting)
    callbacks["/follow/expired"](expiry(robot, stamped_pose(0)))
    complete(run, search)
    assert_that(
        (commands.status().follow()[0].requested(), endpoint.goals()),
        equal_to((True, ["", "search.xml", ""])),
        "Follow did not ignore the late expiry after reacquisition",
    )


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("tick", [0, 4], ids=["1s", "0.8s"])
def test_expiry_before_the_first_map_cannot_leave_follow_requested(
    tick: int, robot: Node, *, deferred: bool
) -> None:
    """Expiry before the first map cannot leave follow requested."""
    run = started_session(deferred=deferred, create=lambda: robot)
    pursuit = early_expiry(run, robot, tick)
    complete(run, pursuit)
    assert_that(
        (run[0].status().released(), len(pursuit[1])),
        equal_to((True, 1)),
        "Follow did not honor Search expiry before its next clock update",
    )


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize(
    ("status", "event"),
    [
        (GoalStatus.STATUS_SUCCEEDED, "inspected"),
        (GoalStatus.STATUS_ABORTED, "blocked"),
    ],
)
def test_a_viewpoint_completed_during_cancellation_cannot_restart(
    status: int, event: str, *, deferred: bool
) -> None:
    """A viewpoint completed during cancellation cannot restart."""
    run = started_session(deferred=deferred)
    commands, endpoint, callbacks, _, _ = run
    search = begin_search(run)
    callbacks["/target/status"](String(data="detected"))
    callbacks["/follow/search_goal"](stamped_pose(7))
    advance_clock(run)
    finish_goal(search, status)
    advance_clock(run)
    assert_that(
        (
            len(search[1]),
            commands.status().follow()[1],
            endpoint.goals(),
        ),
        equal_to((1, event, ["", "search.xml"])),
        "Search did not report the completed viewpoint exactly once",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_a_refused_cancellation_retries_on_update_without_new_sightings(
    *, deferred: bool
) -> None:
    """A refused cancellation retries on update without new sightings."""
    run = started_session(deferred=deferred)
    previous = denied(run)
    immediate = len(previous[1])
    current = renew(run, previous)
    previous[1][-1].set_result(CancelGoal.Response())
    advance_clock(run)
    assert_that(
        (immediate, len(previous[1]), current[1]),
        equal_to((1, 2, [])),
        "Follow did not retry once against the expired goal alone",
    )


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("restart", [False, True])
def test_old_expiry_cannot_interrupt_a_later_sighting(
    robot: Node, *, deferred: bool, restart: bool
) -> None:
    """Deliver the old expiry 600 ms after a newer direct sighting."""
    run = started_session(deferred=deferred, create=lambda: robot)
    commands, _, callbacks, _, _ = run
    tick = 7 if restart else 0
    begin_follow(run, tick)
    delayed = expiry(robot, stamped_pose(tick))
    goal = replacement(run, restart=restart)
    callbacks["/follow/expired"](delayed)
    advance_clock(run)
    assert_that(
        (commands.status().follow()[0].requested(), goal[1]),
        equal_to((True, [])),
        "Follow did not preserve the newer goal after delayed expiry",
    )


def replacement(run: Session, *, restart: bool) -> Goal:
    """Start a direct goal in the same or a new Follow request."""
    commands, _, callbacks, _, _ = run
    if restart:
        commands.stop()
        commands.toggle("follow")
    callbacks["/goal_update"](stamped_pose(7))
    goal = accept_goal(run)
    if restart:
        finish_goal(goal)
        advance_clock(run)
        return accept_goal(run)
    return goal


@pytest.mark.parametrize("deferred", [False, True])
def test_expiry_without_a_direct_goal_releases_follow(
    robot: Node, *, deferred: bool
) -> None:
    """Accept the planner's evidence even before a map permits a goal."""
    run = started_session(deferred=deferred, create=lambda: robot)
    commands, _, callbacks, _, _ = run
    commands.toggle("follow")
    callbacks["/follow/expired"](expiry(robot, stamped_pose(8)))
    advance_clock(run)
    assert_that(
        (commands.status().released(), commands.status().follow()[1]),
        equal_to((True, "expired")),
        "Follow did not release the request without a map",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_superseded_expiry_rearms_the_current_deadline(
    robot: Node, *, deferred: bool
) -> None:
    """Restart the planner from the newer sighting in the same request."""
    run = started_session(deferred=deferred, create=lambda: robot)
    _, _, callbacks, _, _ = run
    begin_follow(run)
    newer = expiry(robot, stamped_pose(7))
    delayed = expiry(robot, stamped_pose(0))
    for tick in (7, 8):
        callbacks["/goal_update"](stamped_pose(tick))
        callbacks["/follow/expired"](delayed)
        advance_clock(run)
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
    commands, *_ = started_session(
        deferred=False, stop=lambda: stops.append(True)
    )
    assert_that(
        (bool(stops), commands.status().returning()[1], commands.available()),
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
    run = started_session(deferred=deferred)
    commands, endpoint, callbacks, _, _ = run
    commands.toggle("follow")
    sighting = PoseStamped()
    sighting.header.stamp = Time(nanoseconds=13_000_000_000 - age).to_msg()
    callbacks["/goal_update"](sighting)
    advance_clock(run)
    assert_that(
        endpoint.goals(),
        equal_to(goals),
        "Follow did not apply the clock skew and goal lifetime",
    )


def pending_viewpoint(run: Session) -> None:
    """Offer a viewpoint while the first pursuit completes."""
    begin_follow(run)
    pursuit = accept_goal(run)
    run[2]["/follow/search_goal"](stamped_pose(2))
    complete(run, pursuit)


def withdraw_pending(run: Session, stops: list[float]) -> tuple[bool, Goal]:
    """Withdraw Follow before acceptance and observe immediate braking."""
    begin_follow(run)
    stops.clear()
    run[0].stop()
    immediate = bool(stops)
    return immediate, accept_goal(run)


def held_stop(run: Session, stops: list[float]) -> bool:
    """Measure braking on a single update."""
    stops.clear()
    run[0].update()
    return bool(stops)


def home_client(endpoint: Nav2Stub, events: Deferred) -> Navigation:
    """Connect Home to a queue with explicit callback delivery."""
    node = created_node()
    return Nav2(node).navigation(
        endpoint,
        Controls(lambda: None, events.callback),
        mapping=(mapped_buffer(node),),
    )


def record_home(
    commands: Navigation,
    endpoint: Nav2Stub,
    callbacks: queue.SimpleQueue[Callable[[], None]],
    response: str,
) -> tuple[Goal, Callable[[], None]]:
    """Record the first Home goal's acceptance and completion callbacks."""
    commands.toggle("home")
    first = acknowledge(endpoint)
    acceptance = callbacks.get_nowait()
    acceptance()
    finish_goal(first)
    result = callbacks.get_nowait()
    result()
    return first, acceptance if response == "acceptance" else result


def replay_home(
    commands: Navigation,
    endpoint: Nav2Stub,
    events: Deferred,
    repeat: Callable[[], None],
) -> Goal:
    """Deliver an old callback while the second Home goal owns motion."""
    commands.toggle("home")
    second = acknowledge(endpoint)
    events.dispatch()
    repeat()
    events.dispatch()
    commands.stop()
    return second


def replay(run: Session) -> None:
    """Replay a sighting captured before the current viewpoint."""
    run[2]["/follow/search_goal"](stamped_pose(11))
    run[2]["/goal_update"](stamped_pose(9))
    advance_clock(run)


def stale(run: Session) -> Goal:
    """Deliver two delayed diagnostics during a fresh pursuit."""
    callbacks = run[2]
    callbacks["/clock"](SimpleNamespace(clock=stamped_pose(17).header.stamp))
    begin_follow(run, 17)
    goal = accept_goal(run)
    callbacks["/clock"](SimpleNamespace(clock=Time(seconds=13).to_msg()))
    callbacks["/target/status"](String(data="stale"))
    callbacks["/target/status"](String(data="stale"))
    advance_clock(run)
    return goal


def expire_goal(run: Session, goal: Goal) -> None:
    """Expire the target and replay the old sighting after cancellation."""
    run[2]["/clock"](SimpleNamespace(clock=Time(seconds=14).to_msg()))
    advance_clock(run)
    advance_clock(run)
    finish_goal(goal)
    run[2]["/goal_update"](stamped_pose(17))
    advance_clock(run)


def restart_follow(run: Session) -> Goal:
    """Withdraw and restart Follow before the initial acceptance."""
    begin_follow(run)
    run[0].stop()
    run[0].toggle("follow")
    run[2]["/goal_update"](stamped_pose(15))
    advance_clock(run)
    return accept_goal(run)


def early_expiry(run: Session, robot: Node, tick: int) -> Goal:
    """Repeat the expiry before the first map arrives."""
    begin_follow(run, tick)
    pursuit = accept_goal(run)
    run[2]["/clock"](
        SimpleNamespace(clock=Time(seconds=13, nanoseconds=50_000_000).to_msg())
    )
    event = expiry(robot, stamped_pose(tick))
    run[2]["/follow/expired"](event)
    run[2]["/follow/expired"](event)
    return pursuit


def denied(run: Session) -> Goal:
    """Reject cancellation of a stale pursuit before the next update."""
    begin_follow(run)
    previous = accept_goal(run)
    run[2]["/clock"](SimpleNamespace(clock=Time(seconds=14).to_msg()))
    advance_clock(run)
    previous[1][0].set_result(CancelGoal.Response())
    run[3].dispatch()
    return previous


def renew(run: Session, previous: Goal) -> Goal:
    """Accept the next goal after the retry."""
    advance_clock(run)
    advance_clock(run)
    finish_goal(previous)
    run[2]["/goal_update"](stamped_pose(39))
    advance_clock(run)
    return accept_goal(run)


def submit(run: Session, mode: Mode) -> None:
    """Leave a requested goal pending at the action server."""
    run[0].toggle(mode)
    run[2]["/goal_update"](stamped_pose(19))
    advance_clock(run)


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("mode", ["home", "follow"])
def test_failed_acceptance_holds_zero_before_and_after_stop(
    mode: Mode, caplog: pytest.LogCaptureFixture, *, deferred: bool
) -> None:
    """Keep control when Nav2 may have accepted an unidentified goal."""
    stops: list[float] = []
    run = started_session(deferred=deferred, stop=lambda: stops.append(0.0))
    submit(run, mode)
    run[1].fail()
    run[3].dispatch()
    held = held_stop(run, stops)
    run[0].stop()
    submit(run, "home" if mode == "follow" else "follow")
    assert_that(
        (
            held,
            held_stop(run, stops),
            run[0].status().released(),
            len(run[1].goals()),
            caplog.messages,
        ),
        equal_to(
            (
                True,
                True,
                False,
                1,
                [f"Nav2 {mode} acceptance failed: Nav2 failed"],
            )
        ),
        "uncertain acceptance did not report the fault and hold zero",
    )


def lost(run: Session, mode: Mode, confirmation: Future) -> Goal:
    """Lose the first result and keep its replacement under test control."""
    submit(run, mode)
    goal = acknowledge(run[1], confirmation)
    advance_clock(run)
    goal[0].set_exception(RuntimeError("Nav2 failed"))
    run[3].dispatch()
    return confirmation, goal[1]


def handover(run: Session, goal: Goal, mode: Mode) -> None:
    """Request a competing goal after Nav2 acknowledges cancellation."""
    goal[1][0].set_result(CancelGoal.Response(goals_canceling=[GoalInfo()]))
    submit(run, "home" if mode == "follow" else "follow")
    run[0].stop()


def traced(
    stops: list[float], outcomes: list[int], *, deferred: bool
) -> Session:
    """Record both manual priority and actual Home completions."""
    events = Deferred(queue.SimpleQueue())
    return connected(
        (created_node(), events),
        [],
        Controls(
            lambda: stops.append(0.0),
            events.callback if deferred else lambda callback: callback,
        ),
        trace=Trace(_completed=(outcomes.append,)),
    )


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("mode", ["home", "follow"])
def test_failed_result_preserves_cancellation_until_confirmed_completion(
    mode: Mode, caplog: pytest.LogCaptureFixture, *, deferred: bool
) -> None:
    """Only a terminal Nav2 response can free motion after a lost result."""
    stops: list[float] = []
    outcomes: list[int] = []
    run = traced(stops, outcomes, deferred=deferred)
    goal = lost(run, mode, Future())
    held = held_stop(run, stops)
    handover(run, goal, mode)
    waiting = len(run[1].goals()), held_stop(run, stops), outcomes.copy()
    complete(run, goal)
    assert_that(
        (
            held,
            len(goal[1]),
            waiting,
            run[0].status().released(),
            caplog.messages,
        ),
        equal_to(
            (
                True,
                1,
                (1, True, []),
                True,
                [f"Nav2 {mode} result failed: Nav2 failed"],
            )
        ),
        "a failed result did not retain the goal until terminal confirmation",
    )


def withdraw(run: Session, mode: Mode) -> Goal:
    """Accept a goal after two Stop requests."""
    submit(run, mode)
    run[0].stop()
    run[0].stop()
    return accept_goal(run)


def failed(run: Session, mode: Mode) -> Goal:
    """Lose a cancellation reply and repeat Stop before the retry."""
    goal = withdraw(run, mode)
    goal[1][0].set_exception(RuntimeError("Nav2 failed"))
    run[3].dispatch()
    run[0].stop()
    advance(run, 249_000_000)
    return goal


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize(("mode", "attempts"), [("home", 1), ("follow", 2)])
def test_failed_cancellation_of_a_late_goal_retries_while_holding_zero(
    mode: Mode,
    attempts: int,
    caplog: pytest.LogCaptureFixture,
    *,
    deferred: bool,
) -> None:
    """Repeated Stop must preserve the cancellation deadline and handle."""
    stops: list[float] = []
    run = started_session(deferred=deferred, stop=lambda: stops.append(0.0))
    goal = failed(run, mode)
    first = len(goal[1])
    advance(run, 250_000_000)
    held = held_stop(run, stops)
    complete(run, goal)
    assert_that(
        (
            first,
            len(goal[1]),
            held,
            run[0].status().released(),
            caplog.messages,
        ),
        equal_to(
            (
                attempts,
                2,
                True,
                True,
                [f"Nav2 {mode} cancellation failed: Nav2 failed"],
            )
        ),
        "a lost cancellation did not retry safely until the result",
    )


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("mode", ["home", "follow"])
def test_a_delayed_refusal_cannot_disturb_the_next_goal(
    mode: Mode, *, deferred: bool
) -> None:
    """Deliver the old refusal after the next goal has been accepted."""
    run = started_session(deferred=deferred)
    goal = withdraw(run, mode)
    complete(run, goal)
    submit(run, mode)
    current = accept_goal(run)
    refuse(goal)
    advance(run, 500_000_000)
    run[0].stop()
    assert_that(
        len(current[1]),
        equal_to(1),
        "a stale refusal did not leave the current goal available for Stop",
    )


@pytest.mark.parametrize("mode", ["home", "follow"])
def test_a_replayed_refusal_cannot_replace_the_current_attempt(
    mode: Mode,
) -> None:
    """Ignore the original cancellation callback during its replacement."""
    callbacks: queue.SimpleQueue[Callable[[], None]] = queue.SimpleQueue()
    run = simulation(
        (created_node(), Deferred(callbacks)),
        [],
        stop=lambda: None,
        deferred=True,
    )
    goal = withdraw(run, mode)
    refuse(goal)
    repeat = callbacks.get_nowait()
    for tick in (250_000_000, 500_000_000):
        repeat()
        advance(run, tick)
    assert_that(
        len(goal[1]),
        equal_to(2),
        "a replayed refusal did not leave the second attempt pending",
    )


def inhibit(run: Session, node: Node, locks: list[Bool]) -> float:
    """Measure shutdown independently of subsequent ROS message delivery."""
    start = time.monotonic()
    Shutdown(run[0], run[3].dispatch, Nav2(node).inhibit())()
    elapsed = time.monotonic() - start
    spin(node, locks)
    return elapsed


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("mode", ["home", "follow"])
def test_shutdown_inhibits_motion_when_result_confirmation_fails(
    mode: Mode, *, deferred: bool
) -> None:
    """Bound even a synchronous failure of the replacement result."""
    node = created_node()
    locks: list[Bool] = []
    node.create_subscription(Bool, "/navigation/inhibit", locks.append, 1)
    run = started_session(deferred=deferred)
    retry = Future()
    retry.set_exception(RuntimeError("Confirmation failed"))
    goal = lost(run, mode, retry)
    elapsed = inhibit(run, node, locks)
    assert_that(
        (elapsed, len(goal[1]), run[0].status().released(), locks),
        contains_exactly(
            less_than(1.5), 1, equal_to(obj=False), [Bool(data=True)]
        ),
        "shutdown did not inhibit an unconfirmed goal within the deadline",
    )


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("mode", ["home", "follow"])
@pytest.mark.parametrize("response", ["acceptance", "result"])
def test_missing_confirmation_cannot_release_motion(
    mode: Mode, response: str, *, deferred: bool
) -> None:
    """Distinguish a missing handle or unknown status from a refusal."""
    stops: list[float] = []
    run = started_session(deferred=deferred, stop=lambda: stops.append(0.0))
    submit(run, mode)
    if response == "acceptance":
        run[1].fail(canceled=True)
    else:
        finish_goal(acknowledge(run[1], Future()), GoalStatus.STATUS_UNKNOWN)
    advance_clock(run)
    assert_that(
        (
            run[0].status().released(),
            held_stop(run, stops),
            len(run[1].goals()),
        ),
        equal_to((False, True, 1)),
        "an unknown action response did not preserve ownership",
    )


def immediate(response: object) -> Future:
    """Complete a Nav2 reply before callback registration."""
    future = Future()
    future.set_result(response)
    return future


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("mode", ["home", "follow"])
def test_a_terminal_result_at_late_acceptance_releases_motion(
    mode: Mode, *, deferred: bool
) -> None:
    """Preserve each mode's Stop ordering when the result is already known."""
    run = started_session(deferred=deferred)
    submit(run, mode)
    run[0].stop()
    attempts = [immediate(CancelGoal.Response())]
    response = NavigateToPose.Impl.GetResultService.Response(
        status=GoalStatus.STATUS_ABORTED
    )
    run[1].reply(
        SimpleNamespace(
            accepted=True,
            get_result_async=partial(immediate, response),
            cancel_goal_async=attempts.pop,
        )
    )
    advance_clock(run)
    assert_that(
        (run[0].status().released(), not attempts, len(run[1].goals())),
        equal_to((True, mode == "follow" or deferred, 1)),
        "late acceptance did not respect a known terminal result during Stop",
    )


def directive(
    owner: GoalInfo, number: int, action: str, position: tuple[float, ...] = ()
) -> String:
    """Issue a versioned decision on a simulated loss."""
    return String(
        data=json.dumps(
            [
                bytes(owner.goal_id.uuid).hex(),
                12_050_000_000,
                28_050_000_000,
                12_900_000_000 + number,
                action,
                position,
            ]
        )
    )


def prediction(
    robot: Node, *, deferred: bool
) -> tuple[Session, GoalInfo, Goal]:
    """Grant the planner while a Follow action awaits cancellation."""
    run = started_session(deferred=deferred, create=lambda: robot)
    begin_follow(run)
    owner = session(robot)
    run[2]["/follow/directive"](directive(owner, 1, "claim"))
    advance_clock(run)
    return run, owner, accept_goal(run)


def predicted(robot: Node, *, deferred: bool) -> tuple[Session, GoalInfo]:
    """Issue a prediction after the last Follow goal ends."""
    run, owner, pursuit = prediction(robot, deferred=deferred)
    run[2]["/follow/directive"](directive(owner, 2, "travel", (1.3, 1.8, 0.3)))
    complete(run, pursuit)
    return run, owner


@pytest.mark.parametrize("deferred", [False, True])
def test_prediction_release_is_required_before_home(
    robot: Node, *, deferred: bool
) -> None:
    """Even a planner awaiting acceptance owns its reservation."""
    run, owner, pursuit = prediction(robot, deferred=deferred)
    commands, endpoint, callbacks, _, _ = run
    commands.toggle("home")
    complete(run, pursuit)
    waiting = endpoint.goals()
    callbacks["/follow/directive"](directive(owner, 2, "release"))
    advance_clock(run)
    assert_that(
        (waiting, endpoint.goals()),
        equal_to(([""], ["", "home.xml"])),
        "Home did not wait for both the planner and the last goal",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_a_withdrawn_prediction_cannot_restart_from_an_old_directive(
    robot: Node,
    *,
    deferred: bool,
) -> None:
    """A later hold supersedes travel even while its acceptance is pending."""
    run, owner = predicted(robot, deferred=deferred)
    send = run[2]["/follow/directive"]
    send(directive(owner, 4, "hold"))
    send(directive(owner, 3, "travel", (1.6, 0.3, 0.2)))
    advance_clock(run)
    goal = accept_goal(run)
    complete(run, goal)
    assert_that(
        (len(goal[1]), run[1].goals()),
        equal_to((1, ["", "search.xml"])),
        "The hold did not cancel the pending action permanently",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_a_same_tick_hold_preempts_the_previous_command(
    robot: Node, *, deferred: bool
) -> None:
    """A map can close the route during the same simulation tick."""
    run, owner = predicted(robot, deferred=deferred)
    goal = accept_goal(run)
    run[2]["/follow/directive"](directive(owner, 2, "hold"))
    advance_clock(run)
    assert_that(
        len(goal[1]),
        equal_to(1),
        "The client did not cancel the old pose during a map update",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_a_fresh_camera_goal_supersedes_a_prediction(
    robot: Node, *, deferred: bool
) -> None:
    """A capture can precede publication of the latest prediction."""
    run, owner = predicted(robot, deferred=deferred)
    goal = accept_goal(run)
    run[2]["/goal_update"](captured(840, 0.75))
    run[2]["/follow/directive"](directive(owner, 4, "travel", (1.6, 0.3, 0.2)))
    complete(run, goal)
    assert_that(
        (len(goal[1]), run[1].goals()),
        equal_to((1, ["", "search.xml", ""])),
        "The capture did not prevent an obsolete plan from resuming",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_a_stale_camera_goal_cannot_supersede_a_prediction(
    robot: Node, *, deferred: bool
) -> None:
    """A delayed duplicate and an unversioned status cannot refresh a loss."""
    run, _ = predicted(robot, deferred=deferred)
    goal = accept_goal(run)
    run[2]["/target/status"](String(data="detected"))
    run[2]["/goal_update"](captured(499, 0.75))
    advance_clock(run)
    assert_that(
        len(goal[1]),
        equal_to(0),
        "The client did not reject an unconfirmed detection",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_stop_before_grant_fences_a_delayed_claim(
    robot: Node, *, deferred: bool
) -> None:
    """A delayed request cannot reserve the idle client after STOP."""
    run = started_session(deferred=deferred, create=lambda: robot)
    begin_follow(run)
    owner = session(robot)
    goal = accept_goal(run)
    run[0].stop()
    run[2]["/follow/directive"](directive(owner, 1, "claim"))
    complete(run, goal)
    assert_that(
        run[0].status().released(),
        equal_to(obj=True),
        "A late reservation did not respect STOP",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_untrusted_pose_fields_cannot_move_the_robot(
    robot: Node, *, deferred: bool
) -> None:
    """Refuse stale, non-finite, incomplete and malformed commands."""
    run, owner, pursuit = prediction(robot, deferred=deferred)
    send = run[2]["/follow/directive"]
    for pose in ((float("nan"), 1.0, 0.3), (1.0, 2.0), (1.0, 2.0, 0.3, 0.7)):
        send(directive(owner, 2, "travel", pose))
    send(String(data="bad"))
    send(directive(owner, -1_200_000_000, "travel", (1.3, 1.8, 0.3)))
    complete(run, pursuit)
    assert_that(
        run[1].goals(),
        equal_to([""]),
        "A corrupt directive did not keep motion withdrawn",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_duplicate_releases_cannot_stop_a_new_sighting(
    robot: Node, *, deferred: bool
) -> None:
    """Preserve Follow after retiring an obsolete planning reservation."""
    run, owner = predicted(robot, deferred=deferred)
    search = accept_goal(run)
    run[2]["/goal_update"](captured(840, 0.75))
    complete(run, search)
    pursuit = accept_goal(run)
    for _ in range(2):
        run[2]["/follow/directive"](directive(owner, 5, "release"))
        advance_clock(run)
    assert_that(
        len(pursuit[1]),
        equal_to(0),
        "The second release did not preserve the new pursuit",
    )


def late_update(run: Session, owner: GoalInfo, *, first: bool) -> None:
    """Deliver expiry and a late camera update in either order."""
    late = partial(run[2]["/goal_update"], captured(16850, 0.7))
    release = partial(
        run[2]["/follow/directive"], directive(owner, 16_100_000_000, "release")
    )
    for deliver in (release, late) if first else (late, release):
        deliver()


def outdated_reply(run: Session, goal: tuple[Goal, ...]) -> None:
    """Complete an old action with either a rejection or an arrival."""
    if goal:
        finish_goal(goal[0], GoalStatus.STATUS_SUCCEEDED)
    else:
        reject(run)


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("first", [False, True])
def test_a_capture_after_expiry_cannot_resume_the_old_request(
    robot: Node, *, deferred: bool, first: bool
) -> None:
    """Enforce the capture deadline even if expiry is still in transit."""
    run, owner = predicted(robot, deferred=deferred)
    goal = accept_goal(run)
    simulated(robot, 29)
    late_update(run, owner, first=first)
    complete(run, goal)
    run[2]["/follow/expired"](
        GoalInfo(goal_id=owner.goal_id, stamp=captured(50, 0.2).header.stamp)
    )
    advance_clock(run)
    assert_that(
        (run[0].status().released(), run[1].goals()),
        equal_to((True, ["", "search.xml"])),
        "A late sighting did not respect the original episode deadline",
    )


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("accepted", [False, True])
def test_an_old_yaw_reply_cannot_block_a_new_view(
    robot: Node, *, deferred: bool, accepted: bool
) -> None:
    """The latest orientation remains eligible after an obsolete reply."""
    run, owner = predicted(robot, deferred=deferred)
    goal = (accept_goal(run),) if accepted else ()
    send = run[2]["/follow/directive"]
    send(directive(owner, 3, "travel", (1.3, 1.8, 1.1)))
    advance_clock(run)
    outdated_reply(run, goal)
    send(directive(owner, 4, "travel", (1.3, 1.8, 1.1)))
    advance_clock(run)
    assert_that(
        run[1].goals(),
        equal_to(["", "search.xml", "search.xml"]),
        "An obsolete orientation did not allow the newer command",
    )


def heading(run: Session, stamp: int, yaw: float) -> None:
    """Deliver filtered headings across the angle discontinuity."""
    message = Odometry()
    message.header.frame_id = "odom"
    message.header.stamp = captured(stamp, 0.0).header.stamp
    message.pose.pose.orientation.z = math.sin(yaw / 2)
    message.pose.pose.orientation.w = math.cos(yaw / 2)
    run[2]["/odometry/filtered"](message)


def nearby(stamp: int) -> OccupancyGrid:
    """Supply a rolling occupancy grid around the base."""
    grid = OccupancyGrid()
    grid.header.frame_id = "odom"
    grid.header.stamp = captured(stamp, 0.0).header.stamp
    grid.info.width = grid.info.height = 40
    grid.info.resolution = 0.05
    grid.info.origin.position.x = grid.info.origin.position.y = -1.0
    grid.data = [0] * 1600
    return grid


def travel(run: Session, owner: GoalInfo, event: str) -> None:
    """Place external overrides on either side of planner reservation."""
    send = run[2]["/follow/directive"]
    if event in {"early", "ready"}:
        interrupt(run, "recovery")
    send(directive(owner, 1, "claim"))
    send(directive(owner, 2, "travel", (1.3, 1.8, 0.3)))
    complete(run, accept_goal(run))
    before_scan(run, event)


def before_scan(run: Session, event: str) -> None:
    """Deliver an event while the travel acceptance is outstanding."""
    if event in {"manual", "recovery"}:
        interrupt(run, event)
    elif event == "pose":
        run[2]["/target/pose"](sighting(971))
    elif event == "ready":
        run[2]["/localization/recovery"](String(data="ready"))


def reserve(run: Session, robot: Node, event: str) -> GoalInfo:
    """Issue a scan before the earlier travel goal is accepted."""
    begin_follow(run)
    owner = session(robot)
    travel(run, owner, event)
    run[2]["/follow/directive"](directive(owner, 3, "scan"))
    heading(run, 1000, 2.98)
    run[2]["/local_costmap/costmap"](nearby(995))
    return owner


def ambiguous(
    robot: Node, *, deferred: bool, event: str = ""
) -> tuple[Session, GoalInfo, SpinStub, list[Spin.Goal]]:
    """Request a scan while travel acceptance is still outstanding."""
    turns: list[Spin.Goal] = []
    spin = SpinStub(turns.append, queue.SimpleQueue())
    run = dataclasses.replace(simulation, _rotations=(spin,))(
        (robot, Deferred(queue.SimpleQueue())),
        [],
        stop=lambda: None,
        deferred=deferred,
    )
    owner = reserve(run, robot, event)
    advance_clock(run)
    return run, owner, spin, turns


def rotating(robot: Node, *, deferred: bool) -> tuple[Session, GoalInfo, Goal]:
    """Accept the scan after canceled travel has ended."""
    run, owner, spin, _ = ambiguous(robot, deferred=deferred)
    complete(run, accept_goal(run))
    goal = acknowledge(spin)
    advance_clock(run)
    return run, owner, goal


@pytest.mark.parametrize("deferred", [False, True])
def test_one_turn_waits_for_terminal_travel_despite_late_acceptance(
    robot: Node, *, deferred: bool
) -> None:
    """A cancellation response alone cannot release the old motion."""
    run, owner, _, turns = ambiguous(robot, deferred=deferred)
    travel = accept_goal(run)
    travel[1][0].set_result(SimpleNamespace(goals_canceling=[1]))
    advance_clock(run)
    before = len(turns)
    complete(run, travel)
    run[2]["/follow/directive"](directive(owner, 4, "scan"))
    advance_clock(run)
    assert_that(
        (
            before,
            [
                (
                    round(t.target_yaw, 5),
                    t.time_allowance.sec,
                    t.time_allowance.nanosec,
                )
                for t in turns
            ],
        ),
        equal_to((0, [(round(math.tau, 5), 15, 50_000_000)])),
        "The single turn did not retain the budget after travel ended",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_a_short_remaining_deadline_disallows_rotation(
    robot: Node, *, deferred: bool
) -> None:
    """Do not start a turn that cannot fit in the original window."""
    run, _, _, turns = ambiguous(robot, deferred=deferred)
    simulated(robot, 24)
    heading(run, 12000, 2.98)
    run[2]["/local_costmap/costmap"](nearby(12000))
    complete(run, accept_goal(run))
    assert_that(
        (turns, run[0].status().follow()[1]),
        equal_to(([], "passive")),
        "A short deadline did not force passive mode",
    )


def sighting(stamp: int) -> PoseStamped:
    """Supply the configured marker pose in the camera output frame."""
    pose = captured(stamp, 0.84)
    pose.header.frame_id = "odom"
    return pose


@pytest.mark.parametrize("deferred", [False, True])
def test_a_fresh_marker_cancels_the_spin_before_a_goal_exists(
    robot: Node, *, deferred: bool
) -> None:
    """Do not wait for a stand-off goal to withdraw the scan."""
    run, owner, goal = rotating(robot, deferred=deferred)
    run[2]["/target/pose"](sighting(920))
    advance_clock(run)
    refuse(goal)
    run[2]["/follow/directive"](directive(owner, 5, "release"))
    run[2]["/goal_update"](sighting(920))
    waiting = run[1].goals()
    complete(run, goal)
    assert_that(
        (waiting, run[1].goals()),
        equal_to((["", "search.xml"], ["", "search.xml", ""])),
        "Follow did not await the refused cancellation's terminal result",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_a_sighting_before_spin_acceptance_cancels_the_late_handle(
    robot: Node, *, deferred: bool
) -> None:
    """An acceptance cannot undo the direct camera handoff."""
    run, _, spin, _ = ambiguous(robot, deferred=deferred)
    complete(run, accept_goal(run))
    run[2]["/goal_update"](sighting(960))
    advance_clock(run)
    goal = acknowledge(spin)
    advance_clock(run)
    assert_that(
        (len(goal[1]), run[1].goals()),
        equal_to((1, ["", "search.xml"])),
        "The delayed Spin handle did not receive exactly one cancellation",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_the_wrong_id_and_a_stale_capture_cannot_stop_a_turn(
    robot: Node, *, deferred: bool
) -> None:
    """An unconfigured ID supplies status only, with no odom pose."""
    run, _, goal = rotating(robot, deferred=deferred)
    run[2]["/target/status"](String(data="not_detected"))
    run[2]["/target/pose"](sighting(499))
    run[2]["/goal_update"](sighting(499))
    run[2]["/target/status"](String(data="detected"))
    advance_clock(run)
    assert_that(
        (len(goal[1]), run[0].status().follow()[1]),
        equal_to((0, "scanning")),
        "A stale or unconfirmed detection did not leave the scan running",
    )


def revolution(run: Session, robot: Node, goal: Goal) -> None:
    """Cross the yaw wrap once and deliver the terminal result."""
    for index in range(1, 9):
        simulated(robot, 13 + index)
        heading(
            run,
            (index + 1) * 1000,
            math.remainder(2.98 + index * 0.79, math.tau),
        )
        advance_clock(run)
    finish_goal(goal, GoalStatus.STATUS_SUCCEEDED)
    advance_clock(run)


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize(
    ("stamp", "expected"),
    [(9000, ["", "search.xml", ""]), (9001, ["", "search.xml"])],
)
def test_a_delayed_frame_must_be_captured_by_the_final_angle(
    robot: Node, stamp: int, expected: list[str], *, deferred: bool
) -> None:
    """A frame captured one millisecond after the turn is too late."""
    run, _, goal = rotating(robot, deferred=deferred)
    revolution(run, robot, goal)
    simulated(robot, 21.3)
    run[2]["/goal_update"](sighting(stamp))
    advance_clock(run)
    simulated(robot, 21.6)
    advance_clock(run)
    assert_that(
        run[1].goals(),
        equal_to(expected),
        "Follow did not respect the physical end of the scan",
    )


def late_activity(robot: Node, run: Session, owner: GoalInfo) -> None:
    """Deliver late map and camera updates after the final angle."""
    simulated(robot, 22)
    advance_clock(run)
    run[2]["/follow/directive"](directive(owner, 9_000_000_000, "release"))
    run[2]["/follow/directive"](
        directive(owner, 9_100_000_000, "travel", (0.9, 0.8, 0.5))
    )
    run[2]["/target/status"](String(data="detected"))
    run[2]["/goal_update"](sighting(9980))
    advance_clock(run)


@pytest.mark.parametrize("deferred", [False, True])
def test_passive_ignores_later_frames_until_an_explicit_restart(
    robot: Node, *, deferred: bool
) -> None:
    """Late map travel, goals and detections cannot resurrect Follow."""
    run, owner, goal = rotating(robot, deferred=deferred)
    revolution(run, robot, goal)
    late_activity(robot, run, owner)
    passive = run[0].status().follow()[1], run[1].goals()
    run[0].toggle("follow")
    run[2]["/goal_update"](sighting(9990))
    advance_clock(run)
    assert_that(
        (passive, run[1].goals()),
        equal_to((("passive", ["", "search.xml"]), ["", "search.xml", ""])),
        "The passive latch did not require a new operator request",
    )


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize(
    "status", [GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_SUCCEEDED]
)
def test_an_aborted_or_unmeasured_turn_cannot_report_success(
    robot: Node, status: int, *, deferred: bool
) -> None:
    """A terminal response alone cannot establish one revolution."""
    run, _, goal = rotating(robot, deferred=deferred)
    finish_goal(goal, status)
    advance_clock(run)
    run[2]["/goal_update"](sighting(980))
    simulated(robot, 13.6)
    advance_clock(run)
    assert_that(
        (run[0].status().follow()[1], run[1].goals()),
        equal_to(("passive", ["", "search.xml"])),
        "A failed turn did not withdraw Follow",
    )


def interrupt(run: Session, reason: str) -> None:
    """Deliver operator input or localization loss via the shared client."""
    if reason == "manual":
        message = Twist()
        message.linear.x = 0.31
        run[2]["/cmd_vel_manual"](message)
    elif reason == "recovery":
        run[2]["/localization/recovery"](String(data="recovering"))
    else:
        (
            partial(run[0].toggle, "follow")
            if reason == "cancel"
            else run[0].stop
        )()


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("reason", ["manual", "recovery", "cancel", "stop"])
def test_operator_or_recovery_interrupts_the_scan_immediately(
    robot: Node, reason: str, *, deferred: bool
) -> None:
    """No other owner can start until the interrupt is confirmed."""
    run, owner, goal = rotating(robot, deferred=deferred)
    interrupt(run, reason)
    run[2]["/follow/directive"](directive(owner, 5, "release"))
    advance_clock(run)
    waiting = run[0].status().released()
    complete(run, goal)
    assert_that(
        (len(goal[1]), waiting, run[0].status().released()),
        equal_to((1, False, True)),
        "The client did not keep motion withdrawn until termination",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_spin_expiry_cannot_resume_from_a_late_result(
    robot: Node, *, deferred: bool
) -> None:
    """The original deadline also binds delayed capture delivery."""
    run, _, goal = rotating(robot, deferred=deferred)
    simulated(robot, 28.1)
    run[2]["/target/pose"](sighting(16010))
    run[2]["/goal_update"](sighting(16010))
    complete(run, goal)
    assert_that(
        (len(goal[1]), run[0].status().follow()[1], run[1].goals()),
        equal_to((1, "passive", ["", "search.xml"])),
        "Expiry did not prevent a delayed capture from restarting Follow",
    )


def almost(run: Session, robot: Node) -> None:
    """Stop just before the last physical heading."""
    for index in range(1, 8):
        simulated(robot, 13 + index)
        heading(run, (index + 1) * 1000, 2.98 + index * 0.89)
        advance_clock(run)


@pytest.mark.parametrize("first", [True, False])
def test_odometry_can_complete_the_scan_after_the_success_response(
    robot: Node, *, first: bool
) -> None:
    """The last heading can be queued behind the action's success."""
    run, _, goal = rotating(robot, deferred=True)
    almost(run, robot)
    simulated(robot, 20.25)
    finish_goal(goal, GoalStatus.STATUS_SUCCEEDED)
    pose = partial(run[2]["/goal_update"], sighting(8230))
    yaw = partial(heading, run, 8230, 2.98 + 6.31)
    for callback in (pose, yaw) if first else (yaw, pose):
        callback()
    advance_clock(run)
    assert_that(
        run[1].goals(),
        equal_to(["", "search.xml", ""]),
        "Late odometry did not preserve the last valid capture",
    )


def unsafe(reason: str) -> OccupancyGrid:
    """Break one of the conditions for a valid rolling map."""
    grid = nearby(0 if reason == "stale" else 999)
    if reason == "rotated":
        grid.info.origin.orientation.z = 0.3
    elif reason == "unknown":
        grid.data[822] = -1
    elif reason == "frame":
        grid.header.frame_id = "map"
    return grid


@pytest.mark.parametrize("reason", ["rotated", "stale", "unknown", "frame"])
def test_a_turn_needs_a_recent_aligned_known_costmap(
    robot: Node, reason: str
) -> None:
    """The local grid must describe the entire disk in odometry coordinates."""
    run, _, _, turns = ambiguous(robot, deferred=True)
    run[2]["/local_costmap/costmap"](unsafe(reason))
    complete(run, accept_goal(run))
    assert_that(
        (turns, run[0].status().follow()[1]),
        equal_to(([], "passive")),
        "Unverified clearance did not prevent Spin",
    )


def test_a_frozen_yaw_after_success_cannot_extend_the_last_frame_window(
    robot: Node,
) -> None:
    """Do not wait for another full rotation to arrive after success."""
    run, _, goal = rotating(robot, deferred=False)
    finish_goal(goal, GoalStatus.STATUS_SUCCEEDED)
    simulated(robot, 13.6)
    heading(run, 1600, 2.98)
    advance_clock(run)
    assert_that(
        run[0].status().follow()[1],
        equal_to("passive"),
        "Unconfirmed success did not end after one observation lifetime",
    )


@pytest.mark.parametrize("event", ["manual", "recovery", "sighting"])
def test_a_scan_can_be_withdrawn_while_travel_is_still_canceling(
    robot: Node, event: str
) -> None:
    """Preemption before late travel release must fence the scan request."""
    run, _, _, turns = ambiguous(robot, deferred=True)
    travel = accept_goal(run)
    if event == "sighting":
        run[2]["/target/pose"](sighting(971))
    else:
        interrupt(run, event)
    complete(run, travel)
    assert_that(
        turns,
        equal_to([]),
        "The scan did not respect preemption during travel release",
    )


def test_a_home_request_waits_for_a_refused_spin_cancellation(
    robot: Node,
) -> None:
    """Home must still wait after the planner has been released."""
    run, owner, goal = rotating(robot, deferred=False)
    run[0].toggle("home")
    refuse(goal)
    run[2]["/follow/directive"](directive(owner, 5, "release"))
    advance_clock(run)
    paused = run[1].goals()
    complete(run, goal)
    assert_that(
        (paused, run[1].goals()),
        equal_to((["", "search.xml"], ["", "search.xml", "home.xml"])),
        "Home did not wait for the Spin result",
    )


def test_shutdown_priority_survives_a_late_spin_result(robot: Node) -> None:
    """Spin cancellation must use its own mux lock until confirmation."""
    signals: list[Bool] = []
    robot.create_subscription(
        Bool, "/navigation/spin_inhibit", signals.append, 10
    )
    run, _, goal = rotating(robot, deferred=False)
    run[0].stop()
    refuse(goal)
    before = lock_values(robot, signals, 1)
    complete(run, goal)
    assert_that(
        (before, lock_values(robot, signals, 2)),
        equal_to(([True], [True, False])),
        "The spin lock did not remain active until terminal acknowledgement",
    )


def lock_values(node: Node, signals: list[Bool], count: int) -> list[bool]:
    """Drain lock messages within a bounded ROS transport interval."""
    executor = SingleThreadedExecutor(context=node.context)
    executor.add_node(node)
    limit = time.monotonic() + 1
    while len(signals) < count and time.monotonic() < limit:
        executor.spin_once(timeout_sec=0.01)
    executor.remove_node(node)
    executor.shutdown(timeout_sec=0.1)
    return [message.data for message in signals]


@pytest.mark.parametrize(
    "event", ["manual", "recovery", "pose", "early", "ready"]
)
@pytest.mark.parametrize("deferred", [False, True])
def test_preemption_before_scan_prevents_a_delayed_turn(
    robot: Node, event: str, *, deferred: bool
) -> None:
    """Remember ongoing recovery even before the initial reservation."""
    run, owner, _, turns = ambiguous(robot, deferred=deferred, event=event)
    if event not in {"early", "ready"}:
        complete(run, accept_goal(run))
    run[2]["/follow/directive"](directive(owner, 4, "release"))
    advance_clock(run)
    assert_that(
        len(turns),
        equal_to(int(event == "ready")),
        "A delayed scan did not respect earlier preemption or recovery",
    )


@pytest.mark.parametrize("topic", ["/target/pose", "/goal_update"])
def test_a_later_goal_cannot_erase_a_capture_at_the_final_angle(
    robot: Node, topic: str
) -> None:
    """Reconcile both camera messages after receiving the final heading."""
    run, _, goal = rotating(robot, deferred=True)
    almost(run, robot)
    simulated(robot, 20.25)
    finish_goal(goal, GoalStatus.STATUS_SUCCEEDED)
    run[2][topic](sighting(8230))
    run[2]["/goal_update"](sighting(8231))
    heading(run, 8230, 2.98 + 6.31)
    advance_clock(run)
    assert_that(
        run[1].goals(),
        equal_to(["", "search.xml", ""]),
        "The later frame did not preserve the earlier valid sighting",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_raw_pose_alone_withdraws_active_map_travel(
    robot: Node, *, deferred: bool
) -> None:
    """The camera can see the target before a stand-off goal is available."""
    run, owner = predicted(robot, deferred=deferred)
    travel = accept_goal(run)
    run[2]["/target/pose"](sighting(949))
    advance_clock(run)
    early = len(travel[1])
    run[2]["/follow/directive"](directive(owner, 5, "release"))
    advance_clock(run)
    assert_that(
        (early, len(travel[1]), run[1].goals()),
        equal_to((1, 1, ["", "search.xml"])),
        "The camera observation did not cancel the old predicted motion",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_localization_loss_before_claim_disallows_predicted_travel(
    robot: Node, *, deferred: bool
) -> None:
    """A later directive cannot override a previous recovery notice."""
    run, _, _, _ = ambiguous(robot, deferred=deferred, event="early")
    assert_that(
        run[1].goals(),
        equal_to([""]),
        "Earlier localization loss did not prevent travel in the map",
    )


@pytest.mark.parametrize("deferred", [False, True])
@pytest.mark.parametrize("state", ["recovering", "failed"])
def test_localization_loss_withdraws_active_map_travel(
    robot: Node, state: str, *, deferred: bool
) -> None:
    """A recovery notice must immediately cancel current predictive travel."""
    run, _ = predicted(robot, deferred=deferred)
    goal = accept_goal(run)
    run[2]["/localization/recovery"](String(data=state))
    run[2]["/localization/recovery"](String(data="ready"))
    complete(run, goal)
    assert_that(
        (len(goal[1]), run[1].goals()),
        equal_to((1, ["", "search.xml"])),
        "Localization loss did not cancel the old predicted destination",
    )


@pytest.mark.parametrize("deferred", [False, True])
def test_odom_search_retains_its_independent_recovery_policy(
    robot: Node, *, deferred: bool
) -> None:
    """The map veto applies only to predictive reservations."""
    run = started_session(deferred=deferred, create=lambda: robot)
    goal = begin_search(run)
    interrupt(run, "recovery")
    advance_clock(run)
    assert_that(
        goal[1],
        equal_to([]),
        "The odometry search did not retain its existing recovery policy",
    )
