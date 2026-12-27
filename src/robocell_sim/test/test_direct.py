"""Tests for direct commands at the MuJoCo wheel boundary."""

import threading
import time
from pathlib import Path

import mujoco
import pytest
from geometry_msgs.msg import Twist, Vector3
from hamcrest import assert_that, equal_to
from robocell_sim.hardware.implementations.motor.actuated import Actuated
from robocell_sim.robot.implementations.drive.differential import Differential
from robocell_sim.robot.implementations.drive.limited import Limited
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.implementations.motor.direct import Direct


@pytest.mark.parametrize(
    ("linear", "age", "paused", "expected"),
    [
        (0.16, 0.0, False, (4.0, 4.0)),
        (0.16, 1.0, False, (0.0, 0.0)),
        (0.16, 0.0, True, (0.0, 0.0)),
        (float("nan"), 0.0, False, (0.0, 0.0)),
    ],
)
def test_direct_applies_only_fresh_finite_commands_during_motion(
    linear: float, age: float, *, paused: bool, expected: tuple[float, float]
) -> None:
    """Only valid commands can produce a nonzero actuator target."""
    data = mujoco.MjData(
        mujoco.MjModel.from_xml_path(
            str(Path(__file__).parents[1] / "models/waffle_pi/workshop.xml")
        )
    )
    pause = threading.Event()
    if paused:
        pause.set()
    Direct(
        (
            Actuated(data, "wheel_left", "wheel_left_joint", pause),
            Actuated(data, "wheel_right", "wheel_right_joint", pause),
        ),
        Limited(Differential(0.04, 0.27), 6.5),
        Latest(((linear, 0.0, time.monotonic() - age),)),
    ).publish()
    assert_that(
        tuple(data.ctrl),
        equal_to(expected),
        "direct control did not apply the expected wheel targets",
    )


def test_command_age_follows_the_selected_clock() -> None:
    """A physics pause cannot age a command in the fixed-step experiment."""
    data = mujoco.MjData(
        mujoco.MjModel.from_xml_path(
            str(Path(__file__).parents[1] / "models/waffle_pi/workshop.xml")
        )
    )
    pause = threading.Event()
    drive = Direct(
        (
            Actuated(data, "wheel_left", "wheel_left_joint", pause),
            Actuated(data, "wheel_right", "wheel_right_joint", pause),
        ),
        Limited(Differential(0.04, 0.27), 6.5),
        Latest(),
        iter((4.0, 4.0, 4.25)).__next__,
    )
    drive.accept(Twist(linear=Vector3(x=0.16)))
    assert_that(
        (drive.speeds(), drive.speeds()),
        equal_to(((4.0, 4.0), (0.0, 0.0))),
        "The drive did not expire the request at 250 ms on its own clock",
    )
