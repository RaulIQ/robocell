"""Tests for optional windows at simulator startup."""

import importlib
import multiprocessing
import signal
import sys
import threading
from collections.abc import Callable, Generator
from concurrent.futures import Future
from contextlib import contextmanager
from functools import partial
from pathlib import Path
from types import SimpleNamespace

import mujoco.viewer
import pytest
import rclpy
from hamcrest import assert_that, equal_to
from rclpy.executors import ExternalShutdownException
from rclpy.utilities import ok, try_shutdown
from robocell_sim.main import main
from robocell_sim.ros.implementations.camera.streamed import Streamed

from test.booted import Booted
from test.interrupted import Interrupted


@pytest.mark.parametrize(
    ("flags", "count"),
    [
        ((), 0),
        (("--route",), 1),
        (("--camera",), 1),
        (("--interactive-rgbd",), 0),
        (("--route", "--camera"), 2),
        (("--route=false", "--camera=false"), 0),
        (("--route=true", "--camera=false"), 1),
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
        "the simulator did not remove the CAN import",
    )


@pytest.mark.parametrize("number", [signal.SIGINT, signal.SIGTERM])
def test_main_keeps_ros_alive_until_the_last_frame_finishes(
    number: int,
) -> None:
    """Stop between frames even when interrupted during publication."""
    context = multiprocessing.get_context("spawn")
    published = context.Event()
    process = context.Process(target=Interrupted(number, published))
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


def broken(error: BaseException, thread: Future[threading.Thread]) -> None:
    """Fail before accepting the first camera frame."""
    thread.set_result(threading.current_thread())
    if ok():
        raise error


def ready(thread: Future[threading.Thread], events: list[str]) -> bool:
    """Keep the viewport open after the renderer has exited."""
    thread.result(timeout=2).join(timeout=2)
    return not events


@contextmanager
def viewport(
    thread: Future[threading.Thread],
    events: list[str],
    state: str,
    _model: mujoco.MjModel,
    _data: mujoco.MjData,
    *,
    key_callback: Callable[[int], None],
) -> Generator[SimpleNamespace]:
    """Record whether the owner stops even with physics suspended."""
    if state == "paused":
        key_callback(ord(" "))
    try:
        yield SimpleNamespace(
            is_running=partial(ready, thread, events),
            sync=lambda **_: events.append("advanced"),
        )
    finally:
        events.append("closed" if ok() else "late")


@pytest.mark.parametrize(
    "failure",
    [
        RuntimeError("Renderer failed"),
        ExternalShutdownException(),
        KeyboardInterrupt(),
    ],
    ids=["renderer", "external", "keyboard"],
)
@pytest.mark.parametrize("state", ["paused", "running"])
def test_main_stops_at_the_first_frame_after_a_camera_failure(
    state: str,
    failure: BaseException,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    """Both the live and paused simulator must close before ROS shutdown."""
    Booted(("--duration=5",), tmp_path, monkeypatch).environment()
    thread: Future[threading.Thread] = Future()
    events: list[str] = []
    monkeypatch.setattr(Streamed, "show", partial(broken, failure, thread))
    monkeypatch.setattr(
        mujoco.viewer,
        "launch_passive",
        partial(viewport, thread, events, state),
    )
    with pytest.raises(
        (RuntimeError, ExternalShutdownException, KeyboardInterrupt)
    ) as error:
        main()
    assert_that(
        (error.value is failure, events, ok()),
        equal_to((True, ["closed"], False)),
        "the simulator did not close the viewport and propagate the failure",
    )


def stop(stopped: threading.Event, _node: object, **_options: object) -> None:
    """Close the owner context while dispatching callbacks."""
    try_shutdown()
    stopped.set()
    raise ExternalShutdownException


def test_main_handles_external_shutdown_in_the_owner_loop(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """Normal ROS shutdown should finish the simulation quietly."""
    Booted(("--headless", "--duration=3"), tmp_path, monkeypatch).environment()
    stopped = threading.Event()
    monkeypatch.setattr(rclpy, "spin_once", partial(stop, stopped))
    main()
    assert_that(
        (stopped.is_set(), ok()),
        equal_to((True, False)),
        "the owner did not complete external ROS shutdown",
    )
