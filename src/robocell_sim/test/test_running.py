"""Tests for bounded workshop physics batches."""

import threading

import mujoco
from hamcrest import assert_that, equal_to
from robocell_sim.hardware.implementations.physics.physical import Physical
from robocell_sim.hardware.implementations.physics.running import Running

from test.delayed import Delayed
from test.noted import Noted


def test_running_returns_to_the_viewer_after_a_slow_step() -> None:
    """Catch-up cannot monopolize the thread that updates the window."""
    data = mujoco.MjData(
        mujoco.MjModel.from_xml_string(
            '<mujoco><option timestep="0.002"/></mujoco>'
        )
    )
    times: list[float] = []
    Running(
        Delayed(Physical(data.model, data), 0.031),
        data,
        threading.Event(),
        Noted(times.append, data),
    ).advance(0.017)
    assert_that(
        times,
        equal_to([0.0, 0.002]),
        "slow catch-up did not yield after one expensive physical step",
    )


def test_running_continues_unfinished_physics_on_the_next_frame() -> None:
    """Yielding preserves every physical step and resumes on the next call."""
    data = mujoco.MjData(
        mujoco.MjModel.from_xml_string(
            '<mujoco><option timestep="0.002"/></mujoco>'
        )
    )
    times: list[float] = []
    physics = Running(
        Delayed(Physical(data.model, data), 0.029),
        data,
        threading.Event(),
        Noted(times.append, data),
    )
    for _ in range(3):
        physics.advance(0.006)
    assert_that(
        times,
        equal_to([0.0, 0.002, 0.002, 0.004, 0.004, 0.006]),
        "yielding did not preserve and resume unfinished physical steps",
    )
