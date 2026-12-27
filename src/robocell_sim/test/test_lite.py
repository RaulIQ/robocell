"""Public observations exercise both headless RoboCell policies."""

from __future__ import annotations

from dataclasses import replace
from math import pi

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.search import Search
from robocell_sim.robot.implementations.following.search_session import Session

try:
    from robocell_lite import contracts as c
    from robocell_sim.lite import Lite
except ModuleNotFoundError as error:
    if error.name != "robocell_lite":
        raise
    pytestmark = pytest.mark.skip(reason="Optional RoboCell Lite is absent")


def corridor(*, fork: bool = False) -> c.Map:
    """Connect an eastbound corridor to two optional transverse arms."""
    grid = c.Grid(c.Point(-1.125, -2.075), 90, 83, 0.05)
    cells = [100] * (grid()["width"] * grid()["height"])
    for y in range(1, 82):
        row = grid()["width"] * y
        if fork:
            cells[row + 48 : row + 63] = [0] * 15
        if y in range(34, 49):
            end = 63 if fork else 89
            cells[row + 1 : row + end] = [0] * (end - 1)
    return c.Map(grid, tuple(cells))


def tick(
    time: float, floor: c.Map, *samples: tuple[float, str, float]
) -> c.Observation:
    """Place the robot at cell (22, 41) on a translated world grid."""
    pose = c.Pose(0, 0, 0)
    return c.Observation(
        time,
        pose,
        floor,
        c.Samples(
            tuple(
                c.Frame(
                    c.Stamp(capture, time, pose),
                    (c.Detection(marker, c.Point(x, 0)),) if marker else (),
                )
                for capture, marker, x in samples
            )
        ),
    )


@pytest.mark.parametrize("predictive", [False, True])
@pytest.mark.parametrize("target", [1.0, 1.2, 2.45])
def test_follow_uses_the_production_standoff(
    *, predictive: bool, target: float
) -> None:
    """Compare the supplied goal and bounded request for an aligned approach."""
    policy = Lite("blue", predictive)
    session = Session(Search(16_000_000_000)).enable(b"blue", 0)
    session = session.remember(200_000_000, (target, 0.0))
    point, _ = session.approach(1.0, (target, 0.0), (0.0, 0.0))
    action = policy.step(tick(0.2, corridor(), (0.2, "blue", target)))
    assert_that(
        action,
        equal_to(
            c.Action(
                c.Command(min(0.22, point[0]), 0),
                c.Diagnostics("Follow", "blue"),
            )
        ),
        "The approach did not match Session",
    )


@pytest.mark.parametrize("predictive", [False, True])
def test_only_new_same_id_frames_restore_following(*, predictive: bool) -> None:
    """Keep the original capture when drops or other markers arrive."""
    policy = Lite("blue", predictive)
    policy.reset()
    floor = corridor()
    observations = (
        tick(0.1, floor, (0.0, "blue", 2)),
        tick(0.5, floor),
        tick(0.6, floor, (0.6, "", 0)),
        tick(0.7, floor, (0.7, "red", 2)),
        tick(0.8, floor, (0.0, "blue", 2)),
        tick(0.9, floor, (0.8, "blue", 2)),
    )
    assert_that(
        [
            policy.step(obs)()["diagnostics"]()["mode"] == "Follow"
            for obs in observations
        ],
        equal_to([True, True, False, False, False, True]),
        "Following did not respect capture age or identity",
    )


@pytest.mark.parametrize("predictive", [False, True])
def test_expired_requests_require_reset(*, predictive: bool) -> None:
    """Forbid a capture at the timeout from renewing the request."""
    policy = Lite("blue", predictive)
    policy.reset()
    floor = corridor()
    initial = tick(0.1, floor, (0.0, "blue", 2))
    first = policy.step(initial)
    expired = policy.step(tick(16.0, floor, (16.0, "blue", 2)))
    policy.reset()
    assert_that(
        (
            expired()["command"],
            policy.step(tick(0, floor))()["command"],
            policy.step(initial),
        ),
        equal_to((c.Command(0, 0), c.Command(0, 0), first)),
        "An expired attempt did not stop or reset cleanly",
    )


def loss(floor: c.Map, *, predictive: bool = True) -> Lite:
    """Lose a moving marker before reaching the intersection."""
    policy = Lite("blue", predictive)
    policy.reset()
    for time in (0.0, 0.2, 0.4):
        policy.step(tick(time, floor, (time, "blue", 0.55 + time)))
    policy.step(tick(0.8, floor))
    return policy


def test_a_split_requests_a_scan_without_prediction() -> None:
    """Leave both unobserved branches open."""
    floor = corridor(fork=True)
    action = loss(floor).step(tick(1.0, floor))
    assert_that(
        action,
        equal_to(c.Action(c.Command(0, 1), c.Diagnostics("Scan", "blue"))),
        "Recovery did not scan at an unresolved junction",
    )


def test_unknown_space_cannot_validate_a_prediction() -> None:
    """Keep unknown cells outside the evidence for movement."""
    floor = corridor()
    unknown = c.Map(floor()["grid"], (-1,) * len(floor()["cells"]))
    action = loss(unknown).step(tick(1.0, unknown))
    assert_that(
        action,
        equal_to(c.Action(c.Command(0, 0), c.Diagnostics("Hold", "blue"))),
        "Recovery did not hold on an unknown map",
    )


def test_a_verified_passage_reports_the_next_tick_forecast() -> None:
    """Preserve the measured velocity along the validated corridor."""
    floor = corridor()
    diagnostics = loss(floor).step(tick(1.0, floor))()["diagnostics"]
    (prediction,) = diagnostics()["predictions"]
    assert_that(
        (
            diagnostics()["mode"],
            prediction()["validated"],
            prediction()["exhausted"],
            prediction()["forecasts"],
        ),
        equal_to(
            ("Predict", True, False, (c.Forecast(1.2, c.Point(1.75, 0)),))
        ),
        "The verified path did not preserve the original capture time",
    )


def test_search_approaches_a_viewpoint_without_claiming_prediction() -> None:
    """Distinguish a reachable view from a supported path."""
    floor = corridor()
    action = loss(floor, predictive=False).step(tick(1.0, floor))
    assert_that(
        (action()["diagnostics"], action()["command"]()["linear"]),
        equal_to((c.Diagnostics("Observe", "blue"), 0.22)),
        "Search did not select the available viewpoint",
    )


def test_finished_paths_cannot_extend_predictive_credit() -> None:
    """Stop emitting forecasts when the measured travel reaches the endpoint."""
    floor = corridor()
    policy = loss(floor)
    policy.step(tick(1.0, floor))
    diagnostics = policy.step(tick(2.4, floor))()["diagnostics"]
    (prediction,) = diagnostics()["predictions"]
    assert_that(
        (
            diagnostics()["mode"],
            prediction()["forecasts"],
            prediction()["exhausted"],
        ),
        equal_to(("Observe", (), True)),
        "The endpoint did not end prediction",
    )


def test_a_scan_stops_after_one_physical_revolution() -> None:
    """Track actual yaw through the wrap and wait for a fresh detection."""
    floor = corridor(fork=True)
    policy = loss(floor)
    commands = [
        policy.step(
            replace(
                tick(1.0 + index * 0.4, floor),
                _pose=c.Pose(0, 0, index * pi / 8),
            )
        )()["command"]()["angular"]
        for index in range(18)
    ]
    assert_that(
        commands,
        equal_to([1] * 16 + [0, 0]),
        "The scan did not end after a full turn",
    )


def test_only_delivered_frames_reach_search() -> None:
    """Ignore a future delivery and a fresh delivery of a stale capture."""
    floor = corridor()
    policy = Lite("blue", _predictive=False)
    early = replace(tick(1.2, floor, (1.0, "blue", 2)), _time=1.1)
    assert_that(
        [
            policy.step(obs)()["diagnostics"]()["mode"]
            for obs in (early, tick(1.6, floor, (1.0, "blue", 2)))
        ],
        equal_to(["Hold", "Hold"]),
        "Search did not validate the delivery and capture times",
    )
