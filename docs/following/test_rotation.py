"""Measure physical rotation and the operator's cancellation trigger."""

import math

import pytest
from hamcrest import assert_that, equal_to

from docs.following.metrics import Pose, Sample, State
from docs.following.rotation import Rotation


@pytest.mark.parametrize(
    ("status", "change", "expected"),
    [(2, 0.06, True), (2, 0.02, False), (2, -0.07, False), (5, 0.09, False)],
)
def test_operator_waits_for_forward_motion_of_an_active_spin(
    status: int, change: float, expected: bool,
) -> None:
    trace = [
        {"event": "spin", "data": [("abc", status)], "receipt_ns": 2000000000},
        {"event": "pose", "time": 1.9, "odom_from_base": [0, 0, 2.3]},
        {"event": "pose", "time": 2.1, "odom_from_base": [0, 0, 3.13]},
        {"event": "pose", "time": 2.2, "odom_from_base": [0, 0, 3.13 + change - math.tau]},
    ]
    assert_that(
        Rotation(trace).interrupt(), equal_to(expected),
        "the operator did not wait for measured rotation after execution began",
    )


def arc(angle: float, drift: float = 0.0) -> list[Sample]:
    cube = Pose(0.1, -2.2, 0.0)
    return [
        Sample(
            2.0 + index / 50,
            State(
                Pose(-2 + (drift if index == 180 else 0), -2.5,
                     math.remainder(3.0 + angle * index / 370, math.tau)),
                cube, cube,
            ),
            0.0, (0.0, 0.85),
        )
        for index in range(371)
    ]


@pytest.mark.parametrize(
    ("angle", "drift", "expected"),
    [(6.303, 0, 1), (6.28, 0, 0), (6.41, 0, 0), (-6.303, 0, 0), (6.303, 0.03, 0)],
)
def test_one_complete_turn_requires_signed_physical_yaw_and_no_translation(
    angle: float, drift: float, expected: int,
) -> None:
    assert_that(
        Rotation([]).measure(arc(angle, drift), 2.0, 9.4)["full_turn"],
        equal_to(expected),
        "the measured turn did not enforce signed rotation and fixed position",
    )


def test_missing_feedback_cannot_prove_an_in_place_turn() -> None:
    samples = arc(6.31)
    assert_that(
        Rotation([]).measure(samples[:95] + samples[132:], 2.0, 9.4)["full_turn"],
        equal_to(0),
        "a long gap in the measured heading did not invalidate the turn",
    )


def records(outcome: str) -> list[dict[str, object]]:
    ending = (
        [(9.4, "spin_succeeded"), (9.5, "passive")] if outcome == "full"
        else [(2.63, "spin_cancel"), (2.7, "spin_canceled")]
    )
    return [{"event": "start", "time": 1.0, "mode": "predictive"}] + [
        {
            "event": "prediction", "time": t,
            "data": {
                "reason": reason, "request": "abc", "capture_ns": 2000000000,
                "deadline_ns": 18000000000, "stamp_ns": round((1 + t) * 1e9),
            },
        }
        for t, reason in [(1.8, "ambiguous"), (2, "scan"), (2.1, "spin_accepted"), *ending]
    ]


@pytest.mark.parametrize(
    ("name", "events", "expected"),
    [
        ("spin_cancel", {"cancel": [2.6]}, 1),
        ("spin_cancel", {"cancel": []}, 0),
        ("spin_cancel", {"cancel": [1.9]}, 0),
        ("spin_cancel", {"cancel": [2.6], "following": [4.1]}, 0),
        ("spin_return", {"following": [2.8]}, 1),
        ("spin_return", {"following": [2.5]}, 0),
    ],
)
def test_cancellation_distinguishes_the_operator_from_a_fresh_marker(
    name: str, events: dict[str, list[float]], expected: int,
) -> None:
    outcome = {"scans": 1, "capture_s": 1, "deadline_s": 17, "canceled": 1}
    if name == "spin_return":
        outcome.update(scan_recovery=1, fresh_s=2.5, episode_1_resumed_s=events["following"][0])
    measured = Rotation(records("cancel")).evaluate(
        name, outcome, arc(6.31), events, (2.1, 2.7, 5),
    )
    assert_that(
        measured["rotation"], equal_to(expected),
        "cancellation did not respect the trigger and release sequence",
    )


@pytest.mark.parametrize("fault", ["none", "ambiguity", "capture", "travel", "angle", "late"])
def test_a_successful_action_alone_cannot_prove_a_full_turn(fault: str) -> None:
    trace = records("full")
    if fault == "ambiguity":
        trace.pop(1)
    if fault == "capture":
        trace[1]["data"]["capture_ns"] += 1
    if fault == "travel":
        trace.append({"event": "navigation", "time": 1.5, "data": [("n", 2)]})
    if fault == "late":
        trace[2]["data"]["stamp_ns"] += 9000000000
    measured = Rotation(trace).evaluate(
        "spin_absent", {"scans": 1, "capture_s": 1, "deadline_s": 17, "passive": 1},
        arc(5.8 if fault == "angle" else 6.31), {}, (2.1, 9.4, 4),
    )
    assert_that(
        measured["rotation"], equal_to(int(fault == "none")),
        "the fork did not require a supported, released and complete rotation",
    )


def test_search_without_spin_does_not_count_as_operator_cancellation() -> None:
    measured = Rotation([{"event": "start", "time": 1, "mode": "search"}]).evaluate(
        "spin_cancel", {"scans": 0, "capture_s": 1, "deadline_s": 17},
        [], {}, (math.inf, math.inf, 0),
    )
    assert_that(
        (measured["applicable"], measured["rotation"]),
        equal_to((0, 0)),
        "a missing Spin incorrectly passed the cancellation check",
    )


def test_a_terminal_result_during_spin_cannot_prove_prior_release() -> None:
    trace = [
        {"event": "navigation", "time": t, "data": [("abc", status)]}
        for t, status in [(1.0, 2), (2.1, 5)]
    ]
    assert_that(
        Rotation(trace).released(2, 9.4), equal_to(False),
        "a late travel cancellation did not invalidate the turn",
    )


def test_stale_spin_status_from_before_dispatch_cannot_support_operator_cancel() -> None:
    measured = Rotation(records("cancel")).evaluate(
        "spin_cancel", {"scans": 1, "capture_s": 1, "deadline_s": 17, "canceled": 1},
        arc(6.31), {"cancel": [2.6]}, (1.3, 2.7, 5),
    )
    assert_that(
        measured["rotation"], equal_to(0),
        "a stale action started before the ambiguity was established",
    )


def test_missing_origin_cannot_confirm_a_rotation() -> None:
    result = Rotation([]).evaluate(
        "spin_absent", {"scans": 1, "capture_s": 1, "deadline_s": 17},
        arc(6.31), {}, (2.1, 9.4, 4),
    )
    assert_that(
        result["rotation"], equal_to(0),
        "the absent timestamp did not prevent measurement of a physical turn",
    )


@pytest.mark.parametrize(("delay", "expected"), [(0, 1), (1, 0)])
def test_operator_and_action_share_one_exact_cancellation_stamp(delay: int, expected: int) -> None:
    trace = records("cancel")
    trace[-2]["data"]["stamp_ns"] = 3780000000
    trace[-1]["data"]["stamp_ns"] = 4080000000
    result = Rotation(trace).evaluate(
        "spin_cancel", {"scans": 1, "capture_s": 1, "deadline_s": 17, "canceled": 1},
        arc(6.31), {"cancel": [3 + (780000000 + delay) * 1e-9 - 1]}, (2.1, 3.08, 5),
    )
    assert_that(
        result["rotation"], equal_to(expected),
        "the cancellation comparison did not preserve nanosecond order",
    )


def test_physical_samples_on_the_exact_boundaries_count_toward_rotation() -> None:
    measured = Rotation([]).measure(arc(6.29), 2.0000000000000004, 9.399999999999999)
    assert_that(
        measured["full_turn"], equal_to(1),
        "roundoff discarded physical samples on the action boundaries",
    )
