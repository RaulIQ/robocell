"""Diagnostic previews use simulated time independently of physics reports."""

import logging
import multiprocessing
from collections.abc import Callable
from contextlib import closing

import mujoco
import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.display.implementations.camera.screen import Screen
from robocell_sim.display.implementations.diagnostics import diagnostics
from robocell_sim.display.implementations.route.window import Window
from robocell_sim.display.implementations.windows import Windows
from robocell_sim.hardware.implementations.imu.accumulated import Accumulated
from robocell_sim.robot.implementations.drive.differential import Differential
from robocell_sim.robot.implementations.odometry.compared import Compared
from robocell_sim.robot.implementations.odometry.gyroscopic import Gyroscopic


def _scene() -> mujoco.MjData:
    data = mujoco.MjData(
        mujoco.MjModel.from_xml_string(
            '<mujoco><size nuserdata="1"/><worldbody>'
            '<body name="base_link" pos="1 2 0"/></worldbody></mujoco>'
        )
    )
    mujoco.mj_forward(data.model, data)
    return data


def _preview(
    data: mujoco.MjData, views: Windows
) -> Callable[[tuple[int, int]], None]:
    drive = Differential(0.037, 0.26)
    odometry = Gyroscopic(drive, 3072, (0.57, 0.84, 0.21), (0, 0, 0.0))
    report = diagnostics(
        data,
        views,
        Accumulated(data, 0),
        Compared(drive, 3072, 0.24, ((0, 0, 0.0, 0.0), (0, 0, 0.0, 0.0))),
    )
    return lambda encoders: report(encoders, odometry)


def test_previews_sample_the_first_frame_and_catch_up_once_per_frame() -> None:
    """The camera and route keep separate deadlines after a delayed frame."""
    data = _scene()
    with (
        closing(multiprocessing.Queue()) as marks,
        closing(multiprocessing.Queue()) as shots,
    ):
        report = _preview(
            data,
            Windows(Window(marks), Screen(shots, data.model, "rgb", (87, 53))),
        )
        counts = []
        for data.time in (0.0, 0.019, 0.042, 0.113, 0.116, 0.118):
            report((0, 0))
            counts.append((marks.qsize(), shots.qsize()))
        assert_that(
            (counts, marks.get(timeout=1)),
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
    data = _scene()
    with closing(multiprocessing.Queue()) as marks:
        report = _preview(data, Windows(Window(marks), None))
        for data.time in (0.113, 0.215):
            report((0, 341))
        assert_that(
            [marks.get(timeout=1)[2] for _ in range(2)],
            equal_to([True, False]),
            "a past slip remained visible after the wheels stopped",
        )
