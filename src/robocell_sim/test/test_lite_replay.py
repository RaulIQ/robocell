"""Check both ROS topics at the Lite controller boundary."""

from __future__ import annotations

from dataclasses import dataclass, replace
from math import nan, pi
from typing import TYPE_CHECKING, final, override

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.ros.implementations.latest import Latest

if TYPE_CHECKING:
    from pathlib import Path

try:
    from robocell_lite import contracts as c
    from robocell_lite import trace
    from robocell_lite.advance import Advance
    from robocell_lite.trial import opened
    from robocell_sim.lite_replay import Replay
except ModuleNotFoundError as error:
    if error.name != "robocell_lite":
        raise
    pytestmark = pytest.mark.skip(reason="Optional RoboCell Lite is absent")
else:

    @final
    @dataclass(frozen=True)
    class Probe(c.Policy):
        """Distinguish both kinds of absence and count nonterminal calls."""

        _count: Latest[int]

        @override
        def reset(self) -> None:
            self._count.write(0)

        @override
        def step(self, observation: c.Observation) -> c.Action:
            index = self._count.read()[0]
            self._count.write(index + 1)
            frames = observation()["samples"]()["frames"]
            steer = len(frames[0]()["detections"]) if frames else -1
            return c.Action(
                c.Command(index, steer), c.Diagnostics("Test", "blue")
            )


def scenario() -> c.Scenario:
    """Deliver delayed frames including a miss beside sparse scans."""
    pose = c.Pose(1, 2, 0)
    limits = c.Limits(1, 2, 3)
    return c.Scenario(
        c.Run(0.1, 0.4, 101, c.Experiment((c.Dropout(0.2, 0.3),))),
        c.Scene(
            c.Grid(c.Point(0, 0), 16, 12, 0.25),
            (),
            c.Robot(pose, 0.1, limits, limits),
            c.Target(c.Pose(2, 2, 0), 0.1, c.Marker("blue", pi, 2), ()),
        ),
        c.Camera(
            c.Pose(0, 0, 0),
            c.Optics(1, 0.1, 2, 3),
            c.Schedule(5, 0.1),
            c.Schedule(5, 0.2),
        ),
    )


def reference() -> trace.Trace:
    """Record privileged events and commands unrelated to the ROS output."""
    simulation = opened(scenario())
    simulation.reset(101)
    while not simulation.finished():
        simulation.step(c.Command(0.14, 0))
    return simulation.trace({"id": "blue"}, trace.Revisions("lite", "policy"))


def test_replay_records_only_exchanged_public_events(tmp_path: Path) -> None:
    """Keep capture times, full snapshots, commands and terminal tick."""
    source = reference()
    calls = Latest[int]()
    replay = Replay(Probe(calls), "ros")
    replay(source)
    path = tmp_path / "response.json"
    trace.write(path, replay(source))
    response = trace.read(path)
    views = trace.observations(
        source, source()["scenario"]()["run"]()["duration"]
    )
    assert_that(
        (
            response()["scenario"],
            response()["controller"],
            response()["revisions"],
            tuple(e()["data"] for e in response()["events"]),
            calls.read(),
        ),
        equal_to(
            (
                source()["scenario"],
                source()["controller"],
                trace.Revisions("ros", "policy"),
                (
                    views[0],
                    c.Command(0, -1),
                    views[1],
                    c.Command(1, 1),
                    views[2],
                    c.Command(2, -1),
                    views[3],
                    c.Command(3, 0),
                    views[4],
                    "finished",
                ),
                (4,),
            )
        ),
        "The recording did not preserve the observed exchange",
    )


def test_velocity_is_recorded_before_simulator_limits() -> None:
    """Check direct command responses independently from action responses."""
    result = Replay(Advance(7.5), "ros")(reference())
    assert_that(
        result()["events"][1],
        equal_to(c.Event(0, 1, c.Command(7.5, 0))),
        "The adapter did not retain the original forward request",
    )


@pytest.mark.parametrize("speed", [nan, True])
def test_invalid_velocity_cannot_cross_the_command_topic(speed: float) -> None:
    """Keep invalid controls out of the evidence."""
    with pytest.raises(ValueError, match="finite"):
        Replay(Advance(speed), "ros")(reference())


def test_unfinished_recordings_cannot_be_replayed() -> None:
    """Reject missing terminal markers."""
    source = reference()
    with pytest.raises(ValueError, match="finished"):
        Replay(Advance(0.2), "ros")(
            replace(source, _events=source()["events"][:-1])
        )


def test_missing_ticks_cannot_turn_into_silent_commands() -> None:
    """An absent observation is different from an empty camera delivery."""
    source = reference()
    events = tuple(
        e
        for e in source()["events"]
        if e()["time"] != source()["scenario"]()["run"]()["step"] * 2
    )
    with pytest.raises(ValueError, match="clock tick"):
        Replay(Advance(0.2), "ros")(replace(source, _events=events))


def test_fractional_nanoseconds_cannot_alias_a_different_tick() -> None:
    """Reject intervals that ROS stamps cannot preserve."""
    source = reference()
    run = replace(source()["scenario"]()["run"], _step=0.09999999999)
    inputs = replace(source()["scenario"], _run=run)
    with pytest.raises(ValueError, match="whole nanoseconds"):
        Replay(Advance(0.2), "ros")(replace(source, _scenario=inputs))


@pytest.mark.parametrize("revision", ["", "unknown", " "])
def test_response_needs_a_real_ros_revision(revision: str) -> None:
    """Preserve the adapter identity in every recording."""
    with pytest.raises(ValueError, match="revision"):
        Replay(Advance(0.2), revision)(reference())
