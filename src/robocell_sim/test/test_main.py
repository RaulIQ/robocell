"""Tests for optional windows at simulator startup."""

import multiprocessing
import signal
from pathlib import Path

import pytest
from hamcrest import assert_that, equal_to, matches_regexp

from test.booted import Booted
from test.interrupted import interrupted


@pytest.mark.parametrize(
    ("flags", "count"),
    [
        ((), 0),
        (("--interactive-rgbd", "--scan-source=depth"), 0),
        (("--route",), 1),
        (("--camera",), 1),
        (("--radar",), 1),
        (("--survey",), 1),
        (("--route", "--camera", "--radar", "--survey"), 4),
        (
            (
                "--route=false",
                "--camera=false",
                "--radar=false",
                "--survey=false",
            ),
            0,
        ),
        (("--route=true", "--camera=false", "--survey=true"), 2),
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


def test_physics_schedules_lidar_servicing_every_step() -> None:
    """The lidar service follows the periodic physics report composition."""
    assert_that(
        (Path(__file__).parents[1] / "robocell_sim/main.py").read_text(),
        matches_regexp(
            r"Joined\(\s*\(\s*Periodic\(\s*data,\s*"
            r"model\.opt\.timestep,\s*serial,"
        ),
        "physics reports did not schedule the lidar service every step",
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
