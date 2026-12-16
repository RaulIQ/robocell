"""Frame timing independent of ROS, displays and wall time."""

import threading

import mujoco
from hamcrest import assert_that, close_to, equal_to
from robocell_sim.hardware.implementations.physics.paced import Paced
from robocell_sim.hardware.implementations.physics.physical import Physical
from robocell_sim.hardware.implementations.physics.timeline import (
    frames,
    timeline,
)


def test_wall_pacing_accounts_for_time_spent_drawing() -> None:
    """Sleep only for the unused part of each frame."""
    ticks = iter([3.0, 3.125, 3.1875, 3.25, 3.5, 3.625])
    waits: list[float] = []
    observed = list(frames(0.125, 0.5, ticks.__next__, waits.append))
    assert_that(
        (observed, waits),
        equal_to(([(3.125, 0.125), (3.25, 0.125)], [0.0625, 0.0])),
        "wall pacing did not account for a slow frame or the duration limit",
    )


def test_pause_discards_elapsed_wall_time_and_resumes_at_the_last_step() -> (
    None
):
    """Do not replay the time spent paused or a previous partial step."""
    data = mujoco.MjData(mujoco.MjModel.from_xml_string("<mujoco/>"))
    pause = threading.Event()
    advance = timeline(data, pause, Paced(Physical(data.model, data), data))
    advance(0.001)
    pause.set()
    advance(8.0)
    pause.clear()
    advance(0.0005)
    assert_that(
        data.time,
        close_to(0.004, 1e-10),
        "the clock did not resume from the last completed physics step",
    )
