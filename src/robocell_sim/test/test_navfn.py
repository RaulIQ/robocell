"""Planning for a hidden target without issuing motion commands."""

from collections.abc import Callable
from dataclasses import dataclass
from functools import partial
from types import SimpleNamespace
from typing import final, override

import pytest
from hamcrest import assert_that, equal_to
from nav2_msgs.action import ComputePathToPose
from rclpy.task import Future
from robocell_sim.robot.interfaces.searching import Point, Trail
from robocell_sim.ros.implementations.pose.navfn import NavFn
from robocell_sim.ros.interfaces.planning_service import Service
from robocell_sim.ros.messages import GoalStatus, PoseStamped

from test.mapping import grid


@final
@dataclass(frozen=True)
class _Service(Service):
    """Record requests and release their answers independently."""

    _sent: list[ComputePathToPose.Goal]
    _pending: Future

    @override
    def server_is_ready(self) -> bool:
        return True

    @override
    def send_goal_async(self, goal: ComputePathToPose.Goal) -> Future:
        self._sent.append(goal)
        return self._pending


@final
@dataclass(frozen=True)
class _Pose:
    """Supply poses in a specific path frame."""

    _frame: str

    def __call__(self, point: Point) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = self._frame
        pose.pose.position.x, pose.pose.position.y = point
        return pose


def reply(points: Trail, frame: str = "map") -> Future:
    """Complete a NavFn request ahead of acceptance."""
    result = ComputePathToPose.Result()
    result.path.header.frame_id = frame
    result.path.poses = list(map(_Pose(frame), points))
    future = Future()
    future.set_result(
        SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED, result=result)
    )
    return future


def accept(pending: Future, result: Future, cancellations: list[int]) -> None:
    """Simulate a delayed reply and a cancellable goal."""
    pending.set_result(
        SimpleNamespace(
            accepted=True,
            get_result_async=partial(next, iter((result,))),
            cancel_goal_async=partial(cancellations.append, 1),
        )
    )


def request(
    plan: NavFn,
    occupancy: int = 0,
    *,
    allowed: bool = True,
    goal: Point = (6.0, 4.0),
) -> None:
    """Submit a right-angle route with a mutable cell on the top branch."""
    cells = [0] * 64
    index = 20
    cells[index] = occupancy
    area = frozenset(
        (i % 8, i // 8) for i in range(64) if allowed or i != index
    )
    plan.request(
        (b"follow", 13, 9, 3),
        (grid(tuple(cells), 8), area),
        ((2.0, 2.0), goal),
        450,
    )


def test_planning_starts_at_the_explicit_target_in_map() -> None:
    """The request cannot use the robot as a default starting position."""
    goals: list[ComputePathToPose.Goal] = []
    request(NavFn(_Service(goals, Future())))
    (goal,) = goals
    assert_that(
        (goal.planner_id, goal.use_start, goal.start, goal.goal),
        equal_to(
            (
                "GridBased",
                True,
                _Pose("map")((2.0, 2.0)),
                _Pose("map")((6.0, 4.0)),
            )
        ),
        "NavFn did not use both supplied map endpoints",
    )


def test_the_validated_bend_keeps_its_metric_vertices() -> None:
    """A result can arrive during registration."""
    points = ((2.0, 2.0), (6.0, 2.0), (6.0, 4.0))
    pending = Future()
    accept(pending, reply(points), [])
    plan = NavFn(_Service([], pending))
    request(plan)
    assert_that(
        plan.result((b"follow", 13, 9, 3), 359),
        equal_to((points, "planned")),
        "NavFn did not preserve the path around the bend",
    )


@pytest.mark.parametrize(
    ("occupancy", "allowed"), [(100, True), (-1, True), (0, False)]
)
def test_sparse_segments_cannot_cross_another_branch_or_a_wall(
    occupancy: int, *, allowed: bool
) -> None:
    """The invalid space lies between vertices."""
    pending = Future()
    plan = NavFn(_Service([], pending))
    request(plan, occupancy, allowed=allowed)
    accept(pending, reply(((2.0, 2.0), (6.0, 2.0), (6.0, 4.0))), [])
    assert_that(
        plan.result((b"follow", 13, 9, 3), 43),
        equal_to(((), "unsafe")),
        "The segment did not stay in the observed passage",
    )


@pytest.mark.parametrize(
    ("points", "frame"),
    [
        ((), "map"),
        (((2.0, 2.0), (6.0, 4.0)), "odom"),
        (((2.15, 2.0), (6.0, 4.0)), "map"),
        (((2.0, 2.0), (6.0, 4.12)), "map"),
        (((2.0, 2.0), (float("nan"), 4.0), (6.0, 4.0)), "map"),
    ],
)
def test_a_malformed_plan_cannot_supply_a_path(
    points: Trail, frame: str
) -> None:
    """Coordinates and frames belong to this request."""
    pending = Future()
    plan = NavFn(_Service([], pending))
    request(plan)
    accept(pending, reply(points, frame), [])
    assert_that(
        plan.result((b"follow", 13, 9, 3), 43)[0],
        equal_to(()),
        "The planner did not reject malformed vertices",
    )


def test_outside_goals_cannot_reach_the_action_endpoint() -> None:
    """Never rely on NavFn to substitute a nearby goal."""
    goals: list[ComputePathToPose.Goal] = []
    request(NavFn(_Service(goals, Future())), goal=(8.0, 4.0))
    assert_that(goals, equal_to([]), "The endpoint did not stay idle")


def test_late_acceptance_is_cancelled_once_without_releasing_home() -> None:
    """Hold ownership even after cancellation until termination."""
    pending = Future()
    plan = NavFn(_Service([], pending))
    request(plan)
    plan.cancel()
    plan.cancel()
    cancellations: list[int] = []
    accept(pending, Future(), cancellations)
    assert_that(
        (cancellations, plan.released()),
        equal_to(([1], False)),
        "Late acceptance did not preserve exclusive planning",
    )


@pytest.mark.parametrize(
    ("identity", "now", "reason"),
    [
        ((b"follow", 13, 9, 3), 450, "timeout"),
        ((b"follow", 13, 9, 4), 439, "obsolete"),
        ((b"follow", 13, 10, 3), 439, "obsolete"),
        ((), 439, "transform"),
    ],
)
def test_an_obsolete_reply_cannot_revive_a_request(
    identity: tuple[bytes, int, int, int] | tuple[()], now: int, reason: str
) -> None:
    """Check time, revision, request identity and transform availability."""
    pending = Future()
    plan = NavFn(_Service([], pending))
    request(plan)
    accept(pending, reply(((2.0, 2.0), (6.0, 4.0))), [])
    assert_that(
        plan.result(identity, now),
        equal_to(((), reason)),
        "The planner did not discard a stale reply",
    )


def test_rejection_does_not_invent_a_straight_line() -> None:
    """An unavailable route remains unavailable."""
    pending = Future()
    plan = NavFn(_Service([], pending))
    request(plan)
    pending.set_result(SimpleNamespace(accepted=False))
    assert_that(
        plan.result((b"follow", 13, 9, 3), 367),
        equal_to(((), "rejected")),
        "A rejected request did not fail safely",
    )


def test_a_replacement_cannot_preempt_the_pending_request() -> None:
    """Wait for termination even when a new revision supersedes a path."""
    pending = Future()
    goals: list[ComputePathToPose.Goal] = []
    plan = NavFn(_Service(goals, pending))
    request(plan)
    answer = Future()
    accept(pending, answer, [])
    plan.request(
        (b"follow", 13, 10, 4),
        (grid((0,), 1), frozenset()),
        ((2.0, 2.0), (3.0, 2.0)),
        460,
    )
    answer.set_result(reply(((2.0, 2.0), (6.0, 4.0))).result())
    assert_that(
        (len(goals), plan.released(), plan.result((b"follow", 13, 9, 3), 59)),
        equal_to((1, True, ((), "obsolete"))),
        "The cancelled path did not stay obsolete after termination",
    )


def test_a_nonterminal_reply_cannot_release_the_server_to_home() -> None:
    """An unknown transport status cannot prove that planning has ended."""
    pending = Future()
    plan = NavFn(_Service([], pending))
    request(plan)
    answer = Future()
    answer.set_result(SimpleNamespace(status=GoalStatus.STATUS_UNKNOWN))
    accept(pending, answer, [])
    assert_that(
        (plan.result((b"follow", 13, 9, 3), 59), plan.released()),
        equal_to((((), "fault"), False)),
        "An unknown status did not retain the planning slot",
    )


def test_stopped_follow_cannot_request_a_path() -> None:
    """The all-zero UUID withdraws Follow."""
    goals: list[ComputePathToPose.Goal] = []
    plan = NavFn(_Service(goals, Future()))
    plan.request(
        (bytes(16), 13, 9, 3),
        (grid((0,) * 64, 8), frozenset({(2, 2), (6, 4)})),
        ((2.0, 2.0), (6.0, 4.0)),
        450,
    )
    assert_that(goals, equal_to([]), "A stopped request did not stay idle")


def test_a_rotated_map_cannot_shift_the_validated_cells() -> None:
    """Grid conversion supports only axis-aligned maps."""
    goals: list[ComputePathToPose.Goal] = []
    plan = NavFn(_Service(goals, Future()))
    mapping = grid((0,) * 64, 8)
    mapping.info.origin.orientation.z = 1.0
    mapping.info.origin.orientation.w = 0.0
    plan.request(
        (b"follow", 13, 9, 3),
        (mapping, frozenset({(2, 2), (6, 4)})),
        ((2.0, 2.0), (6.0, 4.0)),
        450,
    )
    assert_that(goals, equal_to([]), "An invalid map did not block planning")


def delayed(pending: Future) -> Callable[[Future], None]:
    """Capture a callback for replay after termination."""
    callbacks: list[Callable[[Future], None]] = []
    answer = SimpleNamespace(add_done_callback=callbacks.append)
    pending.set_result(
        SimpleNamespace(
            accepted=True,
            get_result_async=partial(next, iter((answer, Future()))),
        )
    )
    return callbacks[0]


def test_a_replayed_result_cannot_release_another_request() -> None:
    """Deliver the old result again during the next request."""
    pending = Future()
    plan = NavFn(_Service([], pending))
    request(plan)
    deliver = delayed(pending)
    result = reply(((2.0, 2.0), (6.0, 4.0)))
    deliver(result)
    plan.request(
        (b"follow", 13, 10, 4),
        (grid((0,) * 64, 8), frozenset({(2, 2), (6, 4)})),
        ((2.0, 2.0), (6.0, 4.0)),
        460,
    )
    deliver(result)
    assert_that(
        plan.released(),
        equal_to(obj=False),
        "The second plan did not retain its own reservation",
    )
