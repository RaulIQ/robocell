"""Replanning through successive extensions of the observed map."""

import base64
import json
import zlib
from array import array
from dataclasses import dataclass, field
from functools import partial
from math import atan2, dist, pi
from types import SimpleNamespace
from typing import final, override

import pytest
from action_msgs.msg import GoalStatus
from hamcrest import assert_that, equal_to, greater_than
from nav2_msgs.action import ComputePathToPose
from rclpy.task import Future
from rclpy.time import Time
from robocell_sim.robot.interfaces.searching import Track
from robocell_sim.ros.implementations.pose.admitted import Admitted
from robocell_sim.ros.implementations.pose.navfn import NavFn
from robocell_sim.ros.implementations.pose.planar import Planar
from robocell_sim.ros.implementations.pose.predictive import Predictive
from robocell_sim.ros.interfaces.planning import (
    Bounds,
    Ends,
    Plan,
    Planning,
    Ticket,
)
from robocell_sim.ros.interfaces.planning_service import Service
from robocell_sim.ros.messages import (
    Buffer,
    GoalInfo,
    OccupancyGrid,
    String,
    Transform,
)

from test.mapping import grid


@final
@dataclass(frozen=True)
class _Service(Planning):
    """Supply only verified paths and count planner requests."""

    _requests: list[Ends]
    _results: list[Plan]
    _busy: list[int] = field(default_factory=list)
    _tickets: list[Ticket] = field(default_factory=list)

    @override
    def request(
        self, ticket: Ticket, bounds: Bounds, ends: Ends, deadline: int
    ) -> None:
        self._requests.append(ends)
        self._tickets.append(ticket)

    @override
    def result(self, ticket: Ticket, now: int) -> Plan:
        if self._results:
            return self._results[-1]
        start, end = self._requests[-1]
        return (start, (end[0], start[1]), end), "planned"

    @override
    def cancel(self) -> None:
        pass

    @override
    def released(self) -> bool:
        return not self._busy


def corridor(length: int) -> OccupancyGrid:
    """Reveal another part of a dead-straight walled corridor."""
    cells = tuple(
        0 if x in range(2, length) and y in range(2, 13) else 100
        for y in range(15)
        for x in range(70)
    )
    message = grid(cells, 70)
    message.info.resolution = 0.1
    message.info.origin.position.x = 0.0
    message.info.origin.position.y = 0.0
    return message


def history() -> Track:
    """Supply three actual captures and a separate recorded trail."""
    return (
        (
            (0, (1.05, 0.75)),
            (500_000_000, (1.30, 0.75)),
            (1_000_000_000, (1.55, 0.75)),
        ),
        ((0.55, 0.75), (1.05, 0.75), (1.3, 0.75)),
        (),
    )


def prediction_with(
    service: Planning,
    events: list[String],
    decisions: list[String],
    distance: float = 0.53,
) -> Predictive:
    """Grant a client reservation for the original loss."""
    prediction = Predictive(
        service,
        (Buffer(), distance, 16_000_000_000),
        (events.append, decisions.append),
    )
    episode = (b"A" * 16, 1_000_000_000, 17_000_000_000)
    prediction.update(2_000_000_000, (episode[0], history()), corridor(33), ())
    grant = GoalInfo(stamp=Time(seconds=1).to_msg())
    grant.goal_id.uuid = list(episode[0])
    prediction.permit(grant)
    return prediction


def test_each_extension_can_extend_an_exhausted_path_without_a_capture() -> (
    None
):
    """Retain speed and unrepresented travel through two map updates."""
    requests: list[Ends] = []
    events: list[String] = []
    prediction = prediction_with(_Service(requests, []), events, [])
    for index, length in enumerate((33, 33, 45, 57)):
        for tick in range(2):
            prediction.update(
                5_000_000_000 + index * 1_000_000_000 + tick * 100_000_000,
                (b"A" * 16, history()),
                corridor(length),
                (Planar(Transform()), base((0.7 + tick * 0.001, 0.75))),
            )
    assert_that(
        [ends[0] for ends in requests],
        equal_to([(1.55, 0.75)] * 3),
        "The planner did not replan only for two real map extensions",
    )


def bend(lower: int, upper: int = 0) -> OccupancyGrid:
    """Reveal up to two arms at the same eastbound bend."""
    cells = [100] * (65 * 83)
    for y in range(1, 82):
        cells[65 * y + 48 : 65 * y + 63] = [
            lower if y in range(1, 34) else upper
        ] * 15
    for y in range(34, 49):
        cells[65 * y + 1 : 65 * y + 63] = [0] * 62
    message = grid(tuple(cells), 65)
    message.info.resolution = 0.05
    message.info.origin.position.x = -0.025
    message.info.origin.position.y = -1.325
    return message


def frontier(*, corner: int = -1) -> OccupancyGrid:
    """Leave a free neighbor beneath the footprint on a mapped strip."""
    cells = [-1] * (68 * 40)
    for y in range(13, 24):
        cells[68 * y + 11 : 68 * y + 62] = [0] * 51
    cells[0] = corner
    message = grid(tuple(cells), 68)
    message.info.resolution = 0.05
    message.info.origin.position.x = -0.175
    message.info.origin.position.y = -0.775
    return message


def base(point: tuple[float, float]) -> Planar:
    """Place a camera-facing base on the recorded map."""
    frame = Transform()
    frame.translation.x, frame.translation.y = point
    return Planar(frame)


def tick(
    prediction: Predictive,
    stamp: int,
    message: OccupancyGrid,
    robot: tuple[float, float] = (0.7, 0.75),
) -> None:
    """Advance the clock without delivering a new sighting."""
    prediction.update(
        stamp,
        (b"A" * 16, history()),
        message,
        (Planar(Transform()), base(robot)),
    )


def test_a_visible_bend_moves_the_standoff_around_the_corner() -> None:
    """Expected travel keeps advancing from the original capture."""
    events: list[String] = []
    prediction = prediction_with(_Service([], []), events, [])
    tick(prediction, 7_000_000_000, corridor(32))
    tick(prediction, 7_200_000_000, bend(100))
    event = json.loads(events[-1].data)
    assert_that(
        (
            event["capture_ns"],
            event["revision"],
            event["reason"],
            event["goal"][2],
            event["goal"][1] > history()[0][-1][1][1],
            event["target"][1] > event["goal"][1],
        ),
        equal_to((1_000_000_000, 2, "passage", pi / 2, True, True)),
        "The robot did not turn onto the newly verified path",
    )


def test_a_shared_view_gives_way_to_a_new_forecast_after_mapping() -> None:
    """Resolve the same lost marker again once its bend becomes visible."""
    events: list[String] = []
    requests: list[Ends] = []
    prediction = prediction_with(_Service(requests, []), events, [])
    message = frontier()
    for x in (*range(11, 26), *range(30, 33)):
        message.data[68 * 24 + x] = 100
    tick(prediction, 4_000_000_000, message, (0.7, 0.15))
    tick(prediction, 7_200_000_000, bend(100))
    view, forecast = (json.loads(event.data) for event in events[-2:])
    assert_that(
        (
            view["reason"],
            [round(value, 3) for value in view["goal"]],
            view["path"],
            [start for start, _ in requests],
            forecast["capture_ns"],
            forecast["deadline_ns"],
            forecast["goal"][2],
            forecast["target"][1] > forecast["goal"][1],
        ),
        equal_to(
            (
                "shared",
                [0.9, 0.2, round(atan2(11, 13), 3)],
                [],
                [(1.55, 0.75)],
                1_000_000_000,
                17_000_000_000,
                pi / 2,
                True,
            )
        ),
        "The near frontier did not lead to a new forecast on the same clock",
    )


def test_travel_stops_after_the_wall_appears() -> None:
    """Withdraw the old goal as soon as the corridor is closed."""
    commands: list[String] = []
    prediction = prediction_with(_Service([], []), [], commands)
    tick(prediction, 6_200_000_000, corridor(52))
    tick(prediction, 6_201_000_000, corridor(17))
    assert_that(
        [json.loads(item.data)[4] for item in commands],
        equal_to(["claim", "travel", "hold"]),
        "A blocked route did not withdraw travel",
    )


def test_a_rejected_observation_moves_beyond_the_failed_neighborhood() -> None:
    """Reject the exact attempt and retain it across another revision."""
    commands: list[String] = []
    prediction = prediction_with(_Service([], []), [], commands)
    stamp = 6_000_000_000
    tick(prediction, stamp, frontier(), (0.35, 0.4))
    x, y, _ = json.loads(commands[-1].data)[5]
    prediction.reject(stamp, (x, y))
    tick(prediction, stamp + 100_000_000, frontier(corner=100), (0.35, 0.4))
    assert_that(
        round(dist((x, y), json.loads(commands[-1].data)[5][:2]), 3),
        greater_than(0.2),
        "The failed viewpoint did not remain excluded",
    )


def test_one_scan_waits_for_a_pending_path_to_terminate() -> None:
    """A late planner answer cannot restore travel after ambiguity."""
    commands, busy = list[String](), list[int]()
    prediction = prediction_with(
        _Service([], [((), "pending")], busy), [], commands
    )
    tick(prediction, 5_000_000_000, corridor(42))
    busy.append(1)
    tick(prediction, 5_010_000_000, bend(0))
    busy.clear()
    for stamp, message in (
        (5_020_000_000, bend(0)),
        (5_030_000_000, corridor(42)),
    ):
        tick(prediction, stamp, message)
    assert_that(
        [json.loads(item.data)[4] for item in commands],
        equal_to(["claim", "hold", "hold", "scan", "hold"]),
        "The planner did not release before exactly one scan",
    )


@pytest.mark.parametrize(
    "reason", ["pending", "unsafe", "rejected", "unavailable", "failed"]
)
def test_failed_plans_expire_on_the_original_clock(reason: str) -> None:
    """The loss timeout also applies while the map or NavFn stalls."""
    commands: list[String] = []
    prediction = prediction_with(_Service([], [((), reason)]), [], commands)
    tick(prediction, 6_000_000_000, corridor(48))
    tick(prediction, 16_999_999_999, corridor(48))
    tick(prediction, 17_000_000_000, corridor(48))
    assert_that(
        [json.loads(item.data)[4] for item in commands],
        equal_to(["claim", "hold", "hold", "release"]),
        "A missing plan did not hold until the original deadline",
    )


@pytest.mark.parametrize("reason", ["failed", "unsafe"])
def test_a_failed_plan_waits_for_new_passage_evidence(
    reason: str,
) -> None:
    """Keep the original capture through repeated equivalent observations."""
    requests, events, counts = list[Ends](), list[String](), list[int]()
    results: list[Plan] = [((), reason)]
    prediction = prediction_with(_Service(requests, results), events, [])
    for stamp in range(2_000_000_000, 15_000_000_000, 1_000_000_000):
        tick(prediction, stamp, corridor(48))
        counts.append(len(requests))
    results.clear()
    tick(prediction, 15_000_000_000, corridor(52))
    report = json.loads(events[-1].data)
    assert_that(
        (
            counts,
            len(requests),
            report["deadline_ns"],
            bool(report["path"]),
        ),
        equal_to(([1] * 13, 2, 17_000_000_000, True)),
        "The planner did not wait for a new passage",
    )


def test_an_irrelevant_cell_does_not_cancel_verified_travel() -> None:
    """An unrelated map correction can reuse an entirely valid path."""
    requests: list[Ends] = []
    commands: list[String] = []
    prediction = prediction_with(_Service(requests, []), [], commands)
    tick(prediction, 6_000_000_000, corridor(50))
    message = corridor(50)
    message.data[0] = -1
    tick(prediction, 6_010_000_000, message)
    assert_that(
        (len(requests), [json.loads(item.data)[4] for item in commands]),
        equal_to((1, ["claim", "travel", "travel"])),
        "A distant map update did not retain the validated route",
    )


def test_a_replacement_cannot_poll_a_displaced_ticket() -> None:
    """An obsolete pending result cannot target a newly revealed bend."""
    tickets: list[Ticket] = []
    service = _Service([], [((), "pending")], [], tickets)
    prediction = prediction_with(service, [], [])
    tick(prediction, 6_000_000_000, corridor(48))
    tick(prediction, 6_100_000_000, bend(100))
    assert_that(
        tickets,
        equal_to(
            [
                (b"A" * 16, 1_000_000_000, 1, 1),
                (b"A" * 16, 1_000_000_000, 2, 2),
            ]
        ),
        "Revision and plan did not advance together",
    )


def test_no_release_before_the_stopped_path_terminates() -> None:
    """An accepted cancellation alone cannot hand the planner to Home."""
    busy: list[int] = []
    commands: list[String] = []
    prediction = prediction_with(
        _Service([], [((), "pending")], busy), [], commands
    )
    tick(prediction, 6_000_000_000, corridor(48))
    busy.append(1)
    prediction.stop(6_050_000_000)
    busy.clear()
    prediction.stop(6_100_000_000)
    assert_that(
        [json.loads(item.data)[4] for item in commands],
        equal_to(["claim", "hold", "hold", "release"]),
        "A late path did not block planner release",
    )


@final
@dataclass(frozen=True)
class _Delayed(Service):
    """Expose the actual NavFn adapter to delayed acceptance and termination."""

    _sent: list[ComputePathToPose.Goal]
    _pending: list[Future]

    @override
    def server_is_ready(self) -> bool:
        return True

    @override
    def send_goal_async(self, goal: ComputePathToPose.Goal) -> Future:
        self._sent.append(goal)
        self._pending.append(Future())
        return self._pending[-1]


def terminate(pending: Future, attempts: list[int]) -> None:
    """Supply a successful obsolete answer after its cancellation."""
    result = Future()
    pending.set_result(
        SimpleNamespace(
            accepted=True,
            get_result_async=partial(next, iter((result,))),
            cancel_goal_async=partial(attempts.append, 1),
        )
    )
    result.set_result(
        SimpleNamespace(
            status=GoalStatus.STATUS_SUCCEEDED,
            result=ComputePathToPose.Result(),
        )
    )


def test_a_late_planner_acceptance_cannot_resume_a_blocked_path() -> None:
    """Reject the previous path before permitting the replacement ticket."""
    attempts, sent, pending = (
        list[int](),
        list[ComputePathToPose.Goal](),
        list[Future](),
    )
    events: list[String] = []
    prediction = prediction_with(NavFn(_Delayed(sent, pending)), events, [])
    tick(prediction, 6_000_000_000, corridor(48))
    tick(prediction, 6_100_000_000, bend(100))
    before = len(sent)
    terminate(pending[0], attempts)
    tick(prediction, 6_200_000_000, bend(100))
    assert_that(
        (before, attempts, len(sent), json.loads(events[-1].data)["reason"]),
        equal_to((1, [1], 2, "pending")),
        "A displaced result did not wait for cancellation and replanning",
    )


def test_a_late_grant_after_stop_cannot_rearm_the_planner() -> None:
    """A closed episode cannot be granted by an outstanding permit."""
    sent: list[Ends] = []
    prediction = Predictive(
        _Service(sent, []),
        (Buffer(), 0.53, 16_000_000_000),
        (lambda _: None, lambda _: None),
    )
    tick(prediction, 3_000_000_000, corridor(45))
    prediction.stop(3_100_000_000)
    grant = GoalInfo(stamp=Time(seconds=1).to_msg())
    grant.goal_id.uuid = list(b"A" * 16)
    prediction.permit(grant)
    tick(prediction, 3_200_000_000, corridor(45))
    assert_that(
        sent,
        equal_to([]),
        "A delayed permit did not stay tied to its withdrawn episode",
    )


def test_tiny_tf_jitter_during_an_unrelated_map_change_keeps_the_goal() -> None:
    """Only a completed and revalidated path can survive the joint change."""
    requests, commands = list[Ends](), list[String]()
    prediction = prediction_with(_Service(requests, []), [], commands)
    tick(prediction, 6_000_000_000, corridor(50))
    message, transform = corridor(50), Transform()
    transform.translation.x = 0.001
    message.data[0] = -1
    prediction.update(
        6_050_000_000,
        (b"A" * 16, history()),
        message,
        (Planar(transform), base((0.701, 0.75))),
    )
    assert_that(
        (len(requests), json.loads(commands[-1].data)[5]),
        equal_to((1, json.loads(commands[-2].data)[5])),
        "An unrelated map correction did not retain the verified goal",
    )


def test_a_short_reversal_cannot_override_a_centered_nearby_target() -> None:
    """Preserve settled stand-off even with a moving final suffix."""
    commands: list[String] = []
    prediction = prediction_with(_Service([], []), [], commands, 1.0)
    observations = tuple(
        (stamp, (x, 0.75))
        for stamp, x in zip(
            (0, 300_000_000, 650_000_000, 1_000_000_000),
            (1.46, 1.25, 1.40, 1.55),
            strict=True,
        )
    )
    prediction.update(
        8_000_000_000,
        (b"A" * 16, (observations, history()[1], ())),
        corridor(45),
        (Planar(Transform()), base((0.7, 0.75))),
    )
    assert_that(
        json.loads(commands[-1].data)[4],
        equal_to("hold"),
        "A short reversal did not retain the settled stand-off",
    )


def obstructed(index: int) -> OccupancyGrid:
    """Place a screen before the base and change a distant cell."""
    message = bend(-1)
    message.data[65 * 41 + 19] = 100
    message.data[index] = -1
    return message


def test_pending_planning_waits_for_clearance_and_cancellation() -> None:
    """Do not restart NavFn when jitter momentarily uncovers a blocked path."""
    requests, busy, events = list[Ends](), list[int](), list[String]()
    prediction = prediction_with(
        _Service(requests, [((), "pending")], busy), events, []
    )
    tick(prediction, 6_000_000_000, bend(-1), (0.685, 0.75))
    busy.append(1)
    for index, x in enumerate((0.686, 0.685, 0.67), start=1):
        tick(
            prediction,
            6_000_000_000 + 100_000_000 * index,
            obstructed(index),
            (x, 0.75),
        )
    pending = len(requests)
    busy.clear()
    tick(prediction, 6_400_000_000, obstructed(4), (0.67, 0.75))
    assert_that(
        (
            pending,
            len(requests),
            [json.loads(e.data)["reason"] for e in events[-4:-2]],
        ),
        equal_to((1, 2, ["braking", "braking"])),
        "An obsolete ticket did not wait for stable clearance and release",
    )


def test_an_exhausted_frontier_preserves_the_robot_standoff() -> None:
    """The last 15 cm of this path turn south before the target stops."""
    events: list[String] = []
    prediction = prediction_with(_Service([], []), events, [])
    tick(prediction, 6_000_000_000, bend(-1))
    event = json.loads(events[-1].data)
    assert_that(
        (
            event["reason"],
            event["outstanding"] > 0,
            [round(value, 3) for value in event["target"]],
            [round(value, 3) for value in event["goal"]],
        ),
        equal_to(("frontier", True, [2.75, 0.6], [2.37, 0.75, 0.0])),
        "The robot did not retain the 53 cm stand-off around the bend",
    )


def test_a_short_trail_cannot_send_the_robot_to_the_estimated_target() -> None:
    """Retain the outstanding prediction without a valid stand-off."""
    events: list[String] = []
    prediction = prediction_with(_Service([], []), events, [], 3.0)
    tick(prediction, 6_000_000_000, bend(-1))
    event = json.loads(events[-1].data)
    assert_that(
        (
            event["action"],
            event["reason"],
            event["goal"],
            event["outstanding"] > 0,
        ),
        equal_to(("hold", "standoff", [], True)),
        "A missing stand-off did not hold the robot behind the frontier",
    )


def test_a_rejected_standoff_stays_retired_after_replanning() -> None:
    """An exhausted target path cannot replace a rejected robot pose."""
    events: list[String] = []
    prediction = prediction_with(_Service([], []), events, [])
    stamp = 6_000_000_000
    tick(prediction, stamp, bend(-1))
    x, y, _ = json.loads(events[-1].data)["goal"]
    prediction.reject(stamp, (x, y))
    tick(prediction, stamp + 100_000_000, bend(-1))
    event = json.loads(events[-1].data)
    assert_that(
        (
            event["action"],
            event["reason"],
            event["goal"],
            event["deadline_ns"],
        ),
        equal_to(("hold", "rejected", [], 17_000_000_000)),
        "The rejected stand-off did not stay excluded until a new view",
    )


def test_a_shorter_frontier_restores_the_full_standoff() -> None:
    """A retained goal cannot cut ten centimetres from the new stand-off."""
    events: list[String] = []
    prediction = prediction_with(_Service([], []), events, [])
    for index, shift in enumerate((0.1, 0.0, 0.05, 0.0, 0.05)):
        message = bend(-1)
        message.info.origin.position.x += shift
        tick(prediction, 6_000_000_000 + 100_000_000 * index, message)
    assert_that(
        [round(json.loads(event.data)["goal"][0], 3) for event in events[-5:]],
        equal_to([2.47, 2.37, 2.37, 2.37, 2.37]),
        "The shorter frontier did not restore the full stand-off",
    )


def test_an_exhausted_path_stays_stable_during_small_tf_changes() -> None:
    """An equivalent map correction retains both the forecast and the goal."""
    requests, events = list[Ends](), list[String]()
    prediction = prediction_with(_Service(requests, []), events, [])
    tick(prediction, 6_000_000_000, bend(-1))
    message, transform = bend(-1), Transform()
    message.data[0] = -1
    transform.translation.x = 0.001
    prediction.update(
        6_100_000_000,
        (b"A" * 16, history()),
        message,
        (Planar(transform), base((0.701, 0.75))),
    )
    assert_that(
        (len(requests), json.loads(events[-1].data)["goal"]),
        equal_to((1, json.loads(events[-2].data)["goal"])),
        "An exhausted path did not retain the unchanged stand-off",
    )


def test_a_disconnected_frontier_uses_a_view_until_the_map_extends() -> None:
    """Wait for useful observations on the original timeline."""
    events: list[String] = []
    requests: list[Ends] = []
    results: list[Plan] = [((), "disconnected")]
    prediction = prediction_with(_Service(requests, results), events, [])
    for stamp in (5_000_000_000, 6_000_000_000):
        tick(prediction, stamp, bend(-1), (0.35, 0.75))
    results.clear()
    tick(prediction, 7_000_000_000, bend(100), (0.35, 0.75))
    first, second, final = (json.loads(e.data) for e in events[-3:])
    assert_that(
        (
            first["result"],
            first["reason"],
            first["action"],
            first["goal"] == second["goal"],
            len(requests),
            final["result"],
            final["deadline_ns"],
        ),
        equal_to(
            (
                "disconnected",
                "observation",
                "travel",
                True,
                2,
                "planned",
                17_000_000_000,
            )
        ),
        "A disconnected frontier did not lead to observation and replanning",
    )


def test_a_finished_passage_faces_the_visible_estimate_across_the_bend() -> (
    None
):
    """The last stand-off can still lie on the incoming leg."""
    events: list[String] = []
    results: list[Plan] = [
        (((1.55, 0.75), (2.35, 0.75), (2.35, 1.05)), "planned")
    ]
    prediction = prediction_with(_Service([], results), events, [])
    tick(prediction, 6_000_000_000, corridor(48))
    x, y, angle = json.loads(events[-1].data)["goal"]
    assert_that(
        (round(x, 2), round(y, 2), round(angle, 3)),
        equal_to((2.12, 0.75, round(atan2(0.3, 0.23), 3))),
        "The camera did not face the visible endpoint at full stand-off",
    )


def test_a_small_correction_across_a_cell_boundary_replaces_the_path() -> None:
    """A correction below one centimetre can still change the start cell."""
    requests, events = list[Ends](), list[String]()
    prediction = prediction_with(_Service(requests, []), events, [])
    for offset in (0.049, 0.051):
        frame = Transform()
        frame.translation.x = offset
        prediction.update(
            5_000_000_000 + int(offset * 1e9),
            (b"A" * 16, history()),
            corridor(48),
            (Planar(frame), base((0.7, 0.75))),
        )
    assert_that(
        [round(start[0], 3) for start, _ in requests],
        equal_to([1.599, 1.601]),
        "The capture did not move to the new planning cell",
    )


def revised(origin: float, spacing: float, length: int) -> OccupancyGrid:
    """Apply a new grid geometry without changing the open corridor."""
    message = corridor(48)
    message.info.origin.position.x = origin
    message.info.resolution = spacing
    message.data.extend([100] * ((length - message.info.height) * 70))
    message.info.height = length
    message.header.stamp.sec = 4
    return message


@pytest.mark.parametrize(
    ("origin", "spacing", "length"),
    [(0.01, 0.1, 15), (0.0, 0.101, 15), (0.0, 0.1, 16)],
)
def test_a_grid_geometry_change_invalidates_the_pending_ticket(
    origin: float, spacing: float, length: int
) -> None:
    """Replace the old reservation even if the endpoints remain navigable."""
    tickets: list[Ticket] = []
    service = _Service([], [((), "pending")], [], tickets)
    events: list[String] = []
    prediction = prediction_with(service, events, [])
    tick(prediction, 3_000_000_000, corridor(48))
    message = revised(origin, spacing, length)
    tick(prediction, 4_000_000_000, message)
    assert_that(
        (len(set(tickets)), json.loads(events[-1].data).get("map_ns")),
        equal_to((2, 4_000_000_000)),
        "The new map did not replace the pending path on its own timestamp",
    )


def test_a_distant_change_cannot_retry_a_rejected_passage() -> None:
    """An unrelated cell outside the passage and its margin changed."""
    requests: list[Ends] = []
    prediction = prediction_with(
        _Service(requests, [((), "disconnected")]), [], []
    )
    tick(prediction, 3_000_000_000, corridor(48))
    message = corridor(48)
    message.data[0] = -1
    tick(prediction, 4_000_000_000, message)
    assert_that(
        len(requests),
        equal_to(1),
        "The disconnected passage did not wait for relevant evidence",
    )


def expansion() -> tuple[OccupancyGrid, OccupancyGrid]:
    """Restore the live single-bend grids at 8.560 and 9.380 seconds."""
    before = archived(
        "eJzt1gEKgCAMheEd1vtfYaESUqK+zVcU7CdKqD4WRKQaRRErEWnrvJVdOWFT"
        "auU20XNZD2Kw8sXJ0HoktBFlhoaUQxpQHul5iviALuyFl8FhTSgESyhlG2xO"
        "mbAVZcDWFGwBFGohFGhBlPZfQDcFTeqmestPddYGddf2qAu2STGnUiLVNAal"
        "REqJVPknIVH5P+eLVBT9qQN3mO+/"
    )
    after = archived(
        "eJzt1gEKgCAMhWEP2/2v8EIjtEzdmysM9hMhRR8LJAI8z7MqhJDX8UindINT"
        "jtJjAecyX2ekjWg8krQWRUNNSiE1KI30PmX4girsg82gsDoUi3UpzupTFDai"
        "CGxMiS0BJbUklNASUai/gGpKNKiWesD0VGVNUHdsirpi61Ao9sUsVYxmQcGQ"
        "giEFQyr+56xIYVHK8/7TDm5jftA="
    )
    return before, after


def archived(encoded: str) -> OccupancyGrid:
    """Restore the shared transform and five-centimetre cells."""
    message = grid(
        tuple(array("b", zlib.decompress(base64.b64decode(encoded)))), 75
    )
    message.info.resolution = 0.05
    message.info.origin.position.x = -0.5249999761581421
    message.info.origin.position.y = -0.9249998331069946
    return message


@pytest.mark.parametrize("label", [0, -1, 100])
def test_an_outgoing_path_survives_only_while_still_safe(label: int) -> None:
    """Only explicit loss of support invalidates the old endpoint."""
    before, after = expansion()
    after.data[31 * 75 + 58] = label
    reports: list[String] = []
    prediction = prediction_with(Admitted(), reports, [], 1.0)
    frame = Transform()
    frame.translation.y = -0.457
    for i, message in enumerate((before, after)):
        prediction.update(
            7_000_000_000 + i * 800_000_000,
            (b"A" * 16, history()),
            message,
            (Planar(frame), base((1.0, 0.15))),
        )
    first, second = (json.loads(e.data) for e in reports[-2:])
    assert_that(
        (
            round(first["path"][-1][1], 2),
            second["path"] == first["path"],
            second["deadline_ns"],
        ),
        equal_to((0.65, label == 0, 17_000_000_000)),
        "The endpoint did not follow the updated passage clearance",
    )


def test_exhaustion_and_extension_keep_one_capture_deadline() -> None:
    """Stop counting the endpoint as progress until the map grows."""
    events: list[String] = []
    prediction = prediction_with(_Service([], []), events, [])
    for size in (33, 57):
        tick(prediction, 5_000_000_000, corridor(size))
    reports = [json.loads(e.data) for e in events[-2:]]
    assert_that(
        [(d["state"], d["capture_ns"], d["deadline_ns"]) for d in reports],
        equal_to(
            [
                ("exhausted", 1_000_000_000, 17_000_000_000),
                ("predicting", 1_000_000_000, 17_000_000_000),
            ]
        ),
        "The extension did not restore prediction on the original clock",
    )
