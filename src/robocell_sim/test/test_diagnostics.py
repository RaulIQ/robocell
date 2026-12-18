"""Diagnostic previews use simulated time independently of physics reports."""

import logging
import multiprocessing
from collections.abc import Iterator
from contextlib import closing
from typing import TYPE_CHECKING

import mujoco
import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.display.implementations.camera.screen import Screen
from robocell_sim.display.implementations.diagnostics import Diagnostics
from robocell_sim.display.implementations.route.window import Window
from robocell_sim.hardware.implementations.imu.accumulated import Accumulated
from robocell_sim.robot.implementations.drive.differential import Differential
from robocell_sim.robot.implementations.odometry.compared import Compared
from robocell_sim.robot.implementations.odometry.gyroscopic import Gyroscopic

if TYPE_CHECKING:
    from multiprocessing.queues import Queue

    import numpy as np
    import numpy.typing as npt
    from robocell_sim.display.implementations.windows import Views
    from robocell_sim.robot.interfaces.odometry import Odometry

    Mark = tuple[tuple[float, float], tuple[float, float], bool]


def built_scene() -> mujoco.MjData:
    """Built scene."""
    data = mujoco.MjData(
        mujoco.MjModel.from_xml_string(
            '<mujoco><size nuserdata="1"/><worldbody>'
            '<body name="base_link" pos="1 2 0"/></worldbody></mujoco>'
        )
    )
    mujoco.mj_forward(data.model, data)
    return data


def previewed(data: mujoco.MjData, views: "Views") -> Diagnostics:
    """Build the diagnostic outputs for this scene."""
    drive = Differential(0.037, 0.26)
    return Diagnostics(
        data,
        views,
        Accumulated(data, 0),
        Compared(drive, 3072, 0.24, ((0, 0, 0.0, 0.0), (0, 0, 0.0, 0.0))),
    )


def readings(
    data: mujoco.MjData, times: tuple[float, ...], ticks: int
) -> Iterator[tuple[tuple[int, int], "Odometry"]]:
    """Supply one encoder reading at each simulation time."""
    odometry = Gyroscopic(
        Differential(0.037, 0.26), 3072, (0.57, 0.84, 0.21), (0, 0, 0.0)
    )
    for data.time in times:
        yield (0, ticks), odometry


def test_previews_sample_the_first_frame_and_catch_up_once_per_frame() -> None:
    """The camera and route keep separate deadlines after a delayed frame."""
    data = built_scene()
    counts: list[tuple[int, int]] = []
    marks: Queue[Mark] = multiprocessing.Queue()
    shots: Queue[npt.NDArray[np.float64]] = multiprocessing.Queue()
    with closing(marks), closing(shots):
        report = previewed(
            data,
            ((Window(marks),), (Screen(shots, data.model, "rgb", (87, 53)),)),
        )
        report(samples(data, marks, shots, counts))
        mark = marks.get(timeout=1)
    assert_that(
        (counts, mark),
        equal_to(
            (
                [(1, 1), (1, 1), (1, 2), (2, 3), (2, 4), (2, 4)],
                ((0.57, 0.84), (1.0, 2.0), False),
            )
        ),
        "the preview times or route positions did not match the scene",
    )


def test_the_route_marks_slip_only_until_the_wheels_regain_grip(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Compare successive readings even when the last totals stay unchanged."""
    monkeypatch.setattr(logging.root.manager, "disable", logging.CRITICAL)
    data = built_scene()
    marks: Queue[Mark] = multiprocessing.Queue()
    with closing(marks):
        report = previewed(data, ((Window(marks),), ()))
        report(readings(data, (0.113, 0.215), 341))
        results = [marks.get(timeout=1)[2] for _ in range(2)]
    assert_that(
        results,
        equal_to([True, False]),
        "the slip warning did not clear when the wheels stopped",
    )


def samples(
    data: mujoco.MjData,
    marks: "Queue[Mark]",
    shots: "Queue[npt.NDArray[np.float64]]",
    counts: list[tuple[int, int]],
) -> Iterator[tuple[tuple[int, int], "Odometry"]]:
    """Record the number of published previews after each sample."""
    for reading in readings(data, (0.0, 0.019, 0.042, 0.113, 0.116, 0.118), 0):
        yield reading
        counts.append((marks.qsize(), shots.qsize()))
