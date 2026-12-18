"""Frame timing independent of ROS, displays and wall time."""

import threading

import mujoco
from hamcrest import assert_that, close_to
from robocell_sim.hardware.implementations.physics.paced import Paced
from robocell_sim.hardware.implementations.physics.physical import Physical
from robocell_sim.hardware.implementations.physics.timeline import Timeline


def test_pause_discards_elapsed_wall_time_and_resumes_at_the_last_step() -> (
    None
):
    """Do not replay the time spent paused or a previous partial step."""
    data = mujoco.MjData(mujoco.MjModel.from_xml_string("<mujoco/>"))
    pause = threading.Event()
    advance = Timeline(
        data, pause, Paced(Physical(data.model, data), data), data.time
    )
    advance, _ = advance(0.001)
    pause.set()
    advance, _ = advance(8.0)
    pause.clear()
    advance(0.0005)
    assert_that(
        data.time,
        close_to(0.004, 1e-10),
        "the clock did not resume from the last completed physics step",
    )
