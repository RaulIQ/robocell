"""Tests for optional windows at simulator startup."""

import importlib
import multiprocessing
import signal
import sys
from pathlib import Path

import pytest
from hamcrest import assert_that, equal_to, matches_regexp
from robocell_sim.hardware.implementations.lidar import raycast, serial
from robocell_sim.hardware.implementations.lidar.serving import Serving
from robocell_sim.hardware.implementations.physics.physical import Physical

from test.booted import Booted
from test.interrupted import interrupted


@pytest.mark.parametrize(
    ("flags", "count"),
    [
        ((), 0),
        (("--interactive-rgbd", "--scan-source=depth"), 0),
        (("--route",), 1),
        (("--camera",), 1),
        (("--scan-source=lidar", "--radar"), 1),
        (("--scan-source=lidar", "--survey"), 1),
        (
            (
                "--scan-source=lidar",
                "--route",
                "--camera",
                "--radar",
                "--survey",
            ),
            4,
        ),
        (
            (
                "--route=false",
                "--camera=false",
                "--radar=false",
                "--survey=false",
            ),
            0,
        ),
        (
            (
                "--scan-source=lidar",
                "--route=true",
                "--camera=false",
                "--survey=true",
            ),
            2,
        ),
    ],
)
def test_main_starts_and_feeds_only_requested_windows(
    flags: tuple[str, ...],
    count: int,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    """Disabled windows allocate no queues; enabled ones start before ROS."""
    assert_that(
        Booted(flags, tmp_path, monkeypatch).events(),
        equal_to((count, [False] * count, [1] * count)),
        "simulator did not start and feed only requested windows before ROS",
    )


def test_physics_schedules_lidar_servicing_every_step(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    """Observe the optional serial service before and after each physics step."""
    events: list[str] = []
    step = Physical.take
    service = Serving.publish

    def advance(physics: Physical) -> None:
        step(physics)
        events.append("step")

    def publish(device: Serving) -> None:
        service(device)
        events.append("scan")

    monkeypatch.setattr(Physical, "take", advance)
    monkeypatch.setattr(Serving, "publish", publish)
    Booted(("--scan-source=lidar",), tmp_path, monkeypatch).events()
    assert_that(
        "".join(events),
        matches_regexp(r"^scan(?:stepscan)+$"),
        "physics did not service the selected lidar after every step",
    )


def test_main_cannot_publish_viewer_movement_commands() -> None:
    """The simulation cannot provide a second source of driving intent."""
    assert_that(
        (Path(__file__).parents[1] / "robocell_sim/main.py")
        .read_text()
        .count("/keyboard/cmd_vel"),
        equal_to(0),
        "simulator did not remove the viewer movement command publisher",
    )


def test_main_cannot_depend_on_can() -> None:
    """The simulation starts with only its ROS wheel and IMU interfaces."""
    assert_that(
        "import can\n"
        in (Path(__file__).parents[1] / "robocell_sim/main.py").read_text(),
        equal_to(obj=False),
        "simulator still imports the removed CAN transport",
    )


@pytest.mark.parametrize("number", [signal.SIGINT, signal.SIGTERM])
def test_main_keeps_ros_alive_until_the_last_frame_finishes(
    number: int,
) -> None:
    """Stop between frames even when interrupted during publication."""
    context = multiprocessing.get_context("spawn")
    published = context.Event()
    process = context.Process(target=interrupted, args=(number, published))
    process.start()
    process.join(timeout=12)
    if process.is_alive():
        process.kill()
        process.join(timeout=2)
    assert_that(
        (process.exitcode, published.is_set()),
        equal_to((0, True)),
        "the simulator did not finish its last frame with ROS available",
    )


def test_importing_main_cannot_parse_the_callers_arguments(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Importing the simulator must leave its caller in control."""
    monkeypatch.setattr(sys, "argv", ["experiment", "--unknown-option"])
    assert_that(
        callable(importlib.import_module("robocell_sim.main").main),
        equal_to(obj=True),
        "the simulator did not expose a callable entry point",
    )


def test_cube_and_obstacle_can_share_the_interactive_workshop(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    """Start both moving bodies with the depth camera enabled."""
    flags = (
        "--interactive-rgbd",
        "--scan-source=depth",
        "--camera",
        "--ros-args",
        "-p",
        "fake_target:=true",
        "-p",
        "fake_obstacle:=true",
        "--",
    )
    assert_that(
        Booted(flags, tmp_path, monkeypatch).events(),
        equal_to((1, [False], [1])),
        "the depth workshop did not start with both simulated bodies",
    )


@pytest.mark.parametrize("flags", [(), ("--scan-source=depth",)])
def test_camera_runs_cannot_construct_a_laser(
    flags: tuple[str, ...],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """No laser hardware or laser display belongs to the default workshop."""

    def unexpected(*_args: object) -> None:
        pytest.fail("the simulator initialized a lidar in camera mode")

    monkeypatch.setattr(raycast, "Raycast", unexpected)
    monkeypatch.setattr(serial, "serial", unexpected)
    assert_that(
        Booted((*flags, "--radar", "--survey"), tmp_path, monkeypatch).events(),
        equal_to((0, [], [])),
        "the simulator did not ignore laser displays in camera mode",
    )
