"""Physical occlusion and independent fixture acceptance."""

import base64
import zlib
from pathlib import Path

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.hardware.implementations.physics.scene import Scene

from docs.following.metrics import Pose, Sample, State
from docs.following.occlusion import Coverage, Occlusion
from docs.following.scenarios import (
    late_partition,
    middle_partition,
    short_partition,
    trials,
)


@pytest.mark.parametrize(
    "layout", ["bends", "junction", "blocked", "continuous", "screened", "recessed"]
)
def test_walls_stop_the_robot_and_hide_the_marker(layout: str) -> None:
    model, _ = Scene(
        Path(__file__).parents[2] / "src/robocell_sim/models/waffle_pi",
        False,
        False,
        False,
    )(0.0, layout)
    assert_that(
        model.geom("screen").contype,
        equal_to(1),
        "the screen did not participate in physical collisions",
    )


def test_visibility_without_a_loss_cannot_pass_as_recovery() -> None:
    state = State(Pose(-2.1, -2.5, 0), Pose(-1.1, -2.5, 0), Pose(0, 0, 0))
    events = {"detection": [0.2, 1.8], "following": [2.1]}
    result = Occlusion(trials()[0], ()).score(
        [
            Sample(1.0, state, 0.1, (0.1, 0.0)),
            Sample(
                1.5,
                State(state.robot, Pose(0.1, -2.0, 0), state.obstacle),
                0.1,
                (0.1, 0.0),
            ),
        ],
        events,
        [],
    )
    assert_that(
        (result["valid"], result["recovered"]),
        equal_to((0, 0)),
        "a visible target incorrectly passed the occlusion fixture",
    )


def test_a_wall_loss_is_valid_even_when_the_robot_never_recovers() -> None:
    state = State(Pose(-2.1, -2.5, 0), Pose(0.1, -2.2, 0), Pose(0, 0, 0))
    events = {"detection": [0.2, 0.3], "following": [0.25]}
    result = Occlusion(trials()[0], ((-0.9, -0.75, -2.4, -2.28),)).score(
        [
            Sample(1.0, state, 0.1, (0.1, 0.0)),
            Sample(
                1.5,
                State(state.robot, Pose(0.1, -2.0, 0), state.obstacle),
                0.1,
                (0.1, 0.0),
            ),
        ],
        events,
        [],
    )
    assert_that(
        (result["valid"], result["recovered"]),
        equal_to((1, 0)),
        "a failed search incorrectly invalidated the fixture",
    )


@pytest.mark.parametrize(
    ("sighting", "resumed", "expected"),
    [(1.9, 2.2, 1), (2.1, 18.0, 0), (17.0, 17.1, 0)],
)
def test_a_fresh_sighting_requires_follow_before_expiry(
    sighting: float,
    resumed: float,
    expected: int,
) -> None:
    state = State(Pose(-2.1, -2.5, 0), Pose(0.1, -2.2, 0), Pose(0, 0, 0))
    result = Occlusion(trials()[0], ((-0.9, -0.75, -2.4, -2.28),)).score(
        [
            Sample(1.0, state, 0.1, (0.1, 0.0)),
            Sample(
                1.5,
                State(state.robot, Pose(0.1, -2.0, 0), state.obstacle),
                0.1,
                (0.1, 0.0),
            ),
        ],
        {"detection": [0.2, 0.3, sighting], "following": [0.25, resumed]},
        [],
    )
    assert_that(
        result["recovered"],
        equal_to(expected),
        "recovery did not respect the original capture deadline",
    )


@pytest.mark.parametrize(
    ("events", "expected"),
    [
        ({"detection": [0.2, 0.3]}, 0),
        ({"detection": [0.2, 0.3, 21.3]}, 1),
        ({"detection": [0.2, 0.3, 21.3], "following": [22.0]}, 0),
    ],
)
def test_late_sightings_must_leave_the_robot_passive(
    events: dict[str, list[float]],
    expected: int,
) -> None:
    state = State(Pose(-2.1, -2.5, 0), Pose(0.1, -2.2, 0), Pose(0, 0, 0))
    scenario = next(s for s in trials() if s.name == "scan_late")
    result = Occlusion(scenario, ((-0.9, -0.75, -2.4, -2.28),)).score(
        [Sample(t, state, 0.0, (0.0, 0.0)) for t in (1, 13, 23)],
        events,
        [
            {"event": "prediction", "time": t, "data": {"reason": reason}}
            for t, reason in [(2, "scan"), (12, "passive")]
        ]
        + [
            {"event": "spin", "time": t, "data": [("abc", code)]}
            for t, code in [(2, 2), (12, 4)]
        ],
    )
    assert_that(
        result["passive"],
        equal_to(expected),
        "the late-sighting fixture did not require a sustained passive stop",
    )


def test_a_turn_is_unknown_only_with_an_aligned_map() -> None:
    trace = [
        {
            "event": "pose",
            "time": 1.81,
            "truth_time": 1.81,
            "truth": [-2.1, -2.5, 0.0],
            "map": [-1.1, -2.5, 0.0],
        },
        {
            "event": "map",
            "time": 0.81,
            "receipt_ns": 1810000000,
            "data": {
                "width": 2,
                "height": 1,
                "origin": [0, 0, 0],
                "frame": "map",
                "resolution": 1.0,
                "cells": base64.b64encode(zlib.compress(bytes([0, 255]))).decode(),
            },
        },
    ]
    assert_that(
        Coverage(trace).known(1.0, (-2.0, -2.45)),
        equal_to((False,)),
        "map-frame translation did not move the tested point to unknown space",
    )


def test_arriving_at_a_vertex_does_not_count_as_turning() -> None:
    state = State(Pose(-2.1, -2.5, 0), Pose(0.1, -2.2, 0), Pose(0, 0, 0))
    result = Occlusion(trials()[0], ((-0.9, -0.75, -2.4, -2.28),)).score(
        [Sample(1.0, state, 0.1, (0.1, 0.0))],
        {"detection": [0.2, 0.3], "following": [0.25]},
        [],
    )
    assert_that(
        result["valid"],
        equal_to(0),
        "a cube that did not leave the corner passed the fixture",
    )


def test_a_new_following_event_after_the_next_loss_cannot_confirm_recovery() -> None:
    state = State(Pose(-2.1, -2.5, 0), Pose(0.1, -2.2, 0), Pose(0, 0, 0))
    result = Occlusion(
        next(s for s in trials() if s.name == "covered_stop"),
        ((-0.9, -0.75, -2.4, -2.28),),
    ).score(
        [Sample(t, state, 0.1, (0.1, 0.0)) for t in (1, 3, 5)],
        {"detection": [0.2, 0.3, 2.0, 4.0], "following": [0.25, 4.1]},
        [],
    )
    assert_that(
        result["recovered"],
        equal_to(0),
        "a later episode incorrectly confirmed the first recovery",
    )


def test_a_stale_capture_cannot_recover_the_target() -> None:
    state = State(Pose(-2.1, -2.5, 0), Pose(0.1, -2.2, 0), Pose(0, 0, 0))
    result = Occlusion(
        next(s for s in trials() if s.name == "covered_stop"),
        ((-0.9, -0.75, -2.4, -2.28),),
    ).score(
        [Sample(t, state, 0.1, (0.1, 0.0)) for t in (1, 1.5)],
        {"detection": [0.2, 0.3, 2.0], "following": [0.25, 2.7]},
        [{"event": "start", "time": 1.0}]
        + [
            {"event": "capture", "data": {"stamp_ns": capture}, "receipt_ns": receipt}
            for capture, receipt in [(1300000000, 1350000000), (3000000000, 3650000000)]
        ],
    )
    assert_that(
        result["recovered"], equal_to(0), "a stale image incorrectly restored tracking"
    )


def test_a_second_spin_cannot_be_a_successful_scan() -> None:
    result = Occlusion(trials()[0], ()).failures(
        {"valid": 1, "scans": 2, "recovered": 1},
    )
    assert_that(bool(result), equal_to(True), "multiple scans did not fail the trial")


@pytest.mark.parametrize(
    "name", ["continuous", "short_partition", "middle_partition", "late_partition"]
)
def test_a_brief_return_before_the_first_turn_does_not_prove_continuity(name: str) -> None:
    scenario = next(
        s for s in (*trials(), short_partition(), middle_partition(), late_partition())
        if s.name == name
    )
    result = Occlusion(scenario, ((-0.9, -0.75, -2.6, -2.0),)).score(
        [
            Sample(
                t,
                State(Pose(-2.1, -2.5, 0), Pose(x, y, 0), Pose(0, 0, 0)),
                0.1,
                (0.1, 0),
            )
            for t, x, y in (
                (0.1, -1.1, -2.2),
                (1.0, -0.1, -2.2),
                (2.5, 0.1, -2.2),
                (3.0, 0.1, -2.0),
                (5.0, 0.1, -1.37),
                (5.5, 0.3, -1.37),
            )
        ],
        {"detection": [0.2, 1.8, 2.0], "following": [0.1, 1.9]},
        [],
    )
    assert_that(result["valid"], equal_to(0), "the loss did not span the required bends")


def test_a_later_unrecovered_wall_loss_cannot_pass_the_whole_run() -> None:
    scenario = next(s for s in trials() if s.name == "covered_stop")
    state = State(Pose(-2.1, -2.5, 0), Pose(0.1, -2.2, 0), Pose(0, 0, 0))
    result = Occlusion(scenario, ((-0.9, -0.75, -2.4, -2.28),)).score(
        [Sample(t, state, 0.1, (0.1, 0.0)) for t in (1, 3, 5)],
        {"detection": [0.2, 0.3, 2.0], "following": [0.25, 2.1]},
        [],
    )
    assert_that(
        (
            result["episode_1_recovered"],
            result["episode_2_recovered"],
            result["recovered"],
        ),
        equal_to((1, 0, 0)),
        "a successful first search incorrectly hid the second failure",
    )


def test_both_departures_must_happen_inside_the_same_capture_gap() -> None:
    scenario = next(s for s in trials() if s.name == "continuous")
    timeline = [
        {
            "event": "pose",
            "time": 1.0,
            "truth_time": 1.0,
            "truth": [-2.1, -2.5, 0.0],
            "map": [-2.1, -2.5, 0.0],
        },
        {
            "event": "map",
            "time": 0.1,
            "receipt_ns": 1000000000,
            "data": {
                "width": 1,
                "height": 1,
                "origin": [0, 0, 0],
                "frame": "map",
                "resolution": 1.0,
                "cells": base64.b64encode(zlib.compress(bytes([0]))).decode(),
            },
        },
    ]
    result = Occlusion(scenario, ((-0.9, -0.75, -2.6, -2.0),)).score(
        [
            Sample(
                t,
                State(Pose(-2.1, -2.5, 0), Pose(x, y, 0), Pose(0, 0, 0)),
                0.1,
                (0.1, 0),
            )
            for t, x, y in (
                (0.1, -1.1, -2.2),
                (1.0, -0.1, -2.2),
                (2.5, 0.1, -2.2),
                (3.0, 0.1, -2.0),
                (5.0, 0.1, -1.37),
                (5.5, 0.3, -1.37),
            )
        ],
        {"detection": [0.2, 6.5], "following": [0.1, 6.8]},
        timeline,
    )
    assert_that(
        (result["valid"], result["recovered"], result["continuous_bends"]),
        equal_to((1, 1, 2)),
        "the aligned grid and ordered departures did not verify recovery",
    )


@pytest.mark.parametrize("name", ["tee_left", "tee_right", "partial"])
def test_observed_entry_or_missing_coverage_cannot_justify_a_scan(name: str) -> None:
    scenario = next(s for s in trials() if s.name == name)
    errors = Occlusion(scenario, ()).failures({"valid": 1, "scans": 1, "recovered": 1})
    assert_that(bool(errors), equal_to(True), "an unnecessary spin did not fail")


@pytest.mark.parametrize(
    ("executing", "terminal", "outcome"),
    [
        (0.25, 4.1, "scan_recovery"),
        (2.1, 13.0, "passive"),
    ],
)
def test_spin_reports_must_belong_to_the_active_scan(
    executing: float,
    terminal: float,
    outcome: str,
) -> None:
    scenario = next(s for s in trials() if s.name == "scan_absent")
    state = State(Pose(-2.1, -2.5, 0), Pose(0.1, -2.2, 0), Pose(0, 0, 0))
    events = (
        {"detection": [0.2, 0.3, 4.0, 13.0, 23.0], "following": [4.5]}
        if outcome == "scan_recovery"
        else {"detection": [0.2, 0.3]}
    )
    result = Occlusion(scenario, ((-0.9, -0.75, -2.4, -2.28),)).score(
        [Sample(t, state, 0.0, (0.0, 0.0)) for t in (1, 13, 23)],
        events,
        [
            {"event": "prediction", "time": t, "data": {"reason": reason}}
            for t, reason in [(2, "scan"), (12, "passive")]
        ]
        + [
            {"event": "spin", "time": t, "data": [("abc", code)]}
            for t, code in [
                (executing, 2),
                (terminal, 4 if outcome == "passive" else 5),
            ]
        ],
    )
    assert_that(result[outcome], equal_to(0), "out-of-order spin events did not fail")


@pytest.mark.parametrize(
    ("layout", "robot", "target"),
    [
        ("partitioned", Pose(-2.1, -2.5, 0), Pose(-0.4, -2.2, 0)),
        ("short_partition", Pose(-2.1, -2.5, 0), Pose(-0.4, -2.2, 0)),
        ("middle_partition", Pose(-2.1, -2.5, 0), Pose(-0.4, -2.2, 0)),
        ("late_partition", Pose(-1.85, -2.47, 0.16), Pose(-0.1, -2.2, 0)),
    ],
)
def test_partition_leaves_an_initial_sighting_and_two_navigable_lanes(
    layout: str, robot: Pose, target: Pose,
) -> None:
    model, _ = Scene(
        Path(__file__).parents[2] / "src/robocell_sim/models/waffle_pi",
        False, False, False,
    )(0.0, layout)
    panel = model.geom("partition")
    inside = model.geom("inside")
    floor = model.geom("south")
    trial = Occlusion(trials()[0], ((
        panel.pos[0] - panel.size[0], panel.pos[0] + panel.size[0],
        panel.pos[1] - panel.size[1], panel.pos[1] + panel.size[1],
    ),))
    origin = Pose(-2.1, -2.5, 0)
    assert_that(
        (
            panel.pos[1] - panel.size[1] - floor.pos[1] - floor.size[1] > 0.59,
            inside.pos[1] - inside.size[1] - panel.pos[1] - panel.size[1] > 0.47,
            trial.hidden(State(origin, Pose(-1.1, -2.2, 0), origin)),
            trial.hidden(State(origin, Pose(-0.4, -2.2, 0), origin)),
            trial.hidden(State(robot, target, origin)),
        ),
        equal_to((True, True, False, layout != "late_partition", True)),
        "the two lanes did not preserve the initial sighting and later occlusion",
    )


def test_a_sighting_before_the_choice_invalidates_a_hidden_turn() -> None:
    scenario = next(s for s in trials() if s.name == "tee_hidden")
    robot = Pose(-2.1, -2.5, 0)
    samples = [
        Sample(t, State(robot, Pose(x, y, 0), robot), 0.0, (0.0, 0.0))
        for t, x, y in [(0.1, -1.0, -2.2), (1, -0.5, -2.2), (2, 0.1, -2.2), (3, 0.1, -1.9)]
    ]
    result = Occlusion(scenario, ((-0.9, -0.75, -2.4, -2.2),)).score(
        samples, {"detection": [0.2, 1.1, 1.5, 2.0, 2.5, 3.0], "following": [1.2]}, [],
    )
    assert_that(
        (result["valid"], result["recovered"]),
        equal_to((0, 0)),
        "the temporary occlusion did not hide the actual choice",
    )


@pytest.mark.parametrize(
    ("name", "near", "far", "span", "expected"),
    [
        ("tee_right", -3.098, -3.142, 200, True),
        ("tee_left", -1.902, -1.858, 200, True),
        ("tee_right", -3.098, -3.107, 200, False),
        ("tee_left", -1.902, -1.893, 200, False),
        ("tee_right", -3.120, -3.230, 900, False),
        ("tee_right", -3.010, -3.142, 200, False),
        ("tee_left", -3.098, -3.142, 200, False),
    ],
)
def test_entry_must_be_provable_at_the_camera_timestamp(
    name: str, near: float, far: float, span: int, expected: bool,
) -> None:
    scenario = next(s for s in trials() if s.name == name)
    trace = [{"event": "start", "time": 1.36}] + [
        {"event": "truth", "data": {"stamp_ns": 13366000000 + offset, "world": [0.46, y]}}
        for offset, y in [(0, near), (span * 1000000, far)]
    ]
    assert_that(
        Occlusion(scenario, ()).entered(trace, 12.172),
        equal_to(expected),
        "the capture did not use consistent bracketing ground truth",
    )


def test_offset_changes_only_the_initial_robot_position() -> None:
    from docs.following.scenarios import robot_origin

    scene = Scene(
        Path(__file__).parents[2] / "src/robocell_sim/models/waffle_pi",
        False, False, False,
    )
    catalog = {s.name: s for s in trials()}
    hidden = catalog["offset_hidden"]
    original = catalog["recessed_hidden"]
    model, data = scene(0.0, hidden.fixture)
    layout, _ = scene(0.0, original.fixture)
    assert_that(
        (tuple(data.qpos[:2]), model.geom_pos.tolist(), model.geom_size.tolist(), hidden.route),
        equal_to((
            robot_origin(hidden)[:2], layout.geom_pos.tolist(), layout.geom_size.tolist(),
            original.route,
        )),
        "the southern start did not preserve the recessed T and cube route",
    )


def test_both_fork_arms_fit_in_the_initial_depth_view() -> None:
    from xml.etree import ElementTree

    model = ElementTree.parse(
        Path(__file__).parents[2] / "src/robocell_sim/models/waffle_pi/forked.xml"
    )
    walls = {
        geom.attrib["name"]: tuple(map(float, geom.attrib["pos"].split() + geom.attrib["size"].split()))
        for geom in model.findall("worldbody/geom")
    }
    middle = walls["divider"]
    assert_that(
        (
            walls["north"][1] - walls["north"][4] - middle[1] - middle[4] > 0.98,
            middle[1] - middle[4] - walls["south"][1] - walls["south"][4] > 0.98,
            middle[0] - middle[3] > -0.31,
            2 * middle[3] >= 1.14,
            walls["screen"][:2],
        ),
        equal_to((True, True, True, True, (-0.82, -2.332))),
        "the physical fork did not preserve the approach and two visible lanes",
    )


@pytest.mark.parametrize(
    ("name", "result", "expected"),
    [
        ("spin_absent", {"rotation": 1}, []),
        ("spin_return", {"rotation": 1}, []),
        ("spin_late", {"rotation": 1}, []),
        ("spin_cancel", {"rotation": 1}, []),
        ("spin_cancel", {"rotation": 0}, ["missing outcome: rotation"]),
        ("spin_absent", {"passive": 1}, ["missing outcome: rotation"]),
    ],
)
def test_the_fork_requires_a_verified_physical_outcome(
    name: str, result: dict[str, float], expected: list[str],
) -> None:
    from docs.following.scenarios import rotations

    scenario = next(s for s in rotations() if s.name == name)
    assert_that(
        Occlusion(scenario, ()).failures({"valid": 1, "scans": 1, **result}),
        equal_to(expected),
        "the extra fork did not require a separate physical measurement",
    )


def test_the_new_mjcf_keeps_the_original_camera_and_screen() -> None:
    import mujoco

    folder = Path(__file__).parents[2] / "src/robocell_sim/models/waffle_pi"
    original = mujoco.MjModel.from_xml_path(str(folder / "junction.xml"))
    fork = mujoco.MjModel.from_xml_path(str(folder / "forked.xml"))
    assert_that(
        (
            fork.cam_fovy.tolist(), fork.cam_pos.tolist(), fork.cam_resolution.tolist(),
            fork.geom("screen").pos.tolist(), fork.geom("screen").size.tolist(),
            fork.key("start").qpos.tolist(),
        ),
        equal_to((
            original.cam_fovy.tolist(), original.cam_pos.tolist(), original.cam_resolution.tolist(),
            original.geom("screen").pos.tolist(), original.geom("screen").size.tolist(),
            original.key("start").qpos.tolist(),
        )),
        "the separate fork did not preserve the camera, initial pose and screen",
    )


@pytest.mark.parametrize("entered", [False, True])
def test_the_robot_cannot_choose_an_arm_before_the_scan(entered: bool) -> None:
    from docs.following.scenarios import rotations

    outcome = {"valid": 1, "scans": 1, "rotation": 1, "branch_entry": int(entered)}
    assert_that(
        bool(Occlusion(rotations()[0], ()).failures(outcome)),
        equal_to(entered),
        "a successful rotation did not exclude an earlier unsupported choice",
    )


def test_a_measured_passive_turn_needs_a_matching_physical_gap() -> None:
    import math

    from docs.following.scenarios import rotations

    cube = Pose(-0.2, -2.2, 0)
    samples = [
        Sample(
            index / 50,
            State(
                Pose(-2, -2.5, math.remainder(min(max(index - 100, 0), 370) * 6.31 / 370, math.tau)),
                cube, cube,
            ),
            0.0, (0.0, 0.0),
        )
        for index in range(1250)
    ]
    trace = [
        {"event": "start", "time": 1.0, "mode": "predictive"},
        {"event": "capture", "data": {"stamp_ns": 2000000000}, "receipt_ns": 2100000000},
    ] + [
        {
            "event": "prediction", "time": t, "receipt_ns": round((1 + t) * 1e9),
            "data": {
                "reason": reason, "request": "abc", "capture_ns": 2000000000,
                "deadline_ns": 18000000000, "stamp_ns": round((1 + t) * 1e9),
            },
        }
        for t, reason in [
            (1.8, "ambiguous"), (2, "scan"), (2.1, "spin_accepted"),
            (9.4, "spin_succeeded"), (9.5, "passive"),
        ]
    ] + [
        {"event": "spin", "receipt_ns": stamp, "data": [("abc", status)]}
        for stamp, status in [(3100000000, 2), (10400000000, 4)]
    ]
    trial = Occlusion(rotations()[0], ((-0.865, -0.775, -2.374, -2.290),))
    assert_that(
        trial.failures(trial.score(samples, {}, trace)), equal_to([]),
        "matching map, action and physical evidence did not confirm the turn",
    )
