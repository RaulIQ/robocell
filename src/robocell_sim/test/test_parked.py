"""Tests for the travel that has read no wheel encoder yet."""

import math
import secrets
from pathlib import Path
from typing import TYPE_CHECKING

import mujoco
from hamcrest import assert_that, close_to, equal_to, less_than
from robocell_sim.hardware.implementations.wheels.simulated import Simulated
from robocell_sim.robot.implementations.drive.differential import Differential
from robocell_sim.robot.implementations.odometry.parked import Parked

if TYPE_CHECKING:
    from robocell_sim.robot.interfaces.travel import Travel


def test_parked_stands_where_the_robot_starts() -> None:
    """Before any reading the position is the one the robot starts at."""
    pose = (
        secrets.SystemRandom().uniform(-3.0, 3.0),
        secrets.SystemRandom().uniform(-3.0, 3.0),
        secrets.SystemRandom().uniform(-math.pi, math.pi),
    )
    assert_that(
        Parked(Differential(0.033, 0.288), 4096, pose).position(),
        equal_to(pose[:2]),
        "parked travel did not stand where the robot starts",
    )


def test_parked_faces_where_the_robot_starts() -> None:
    """Before any reading the heading is the one the robot starts with."""
    heading = secrets.SystemRandom().uniform(-math.pi, math.pi)
    assert_that(
        Parked(
            Differential(0.033, 0.288), 4096, (0.4, -1.2, heading)
        ).heading(),
        equal_to(heading),
        "parked travel did not face where the robot starts",
    )


def test_parked_reports_no_velocity() -> None:
    """Without two readings there is no interval, so the robot stands still."""
    assert_that(
        Parked(Differential(0.033, 0.288), 4096, (0.4, -1.2, 0.3)).velocity(),
        equal_to((0.0, 0.0)),
        "parked travel did not stand still",
    )


def test_parked_counts_from_the_first_reading() -> None:
    """The first counts only set the origin, so the robot does not leap."""
    assert_that(
        Parked(Differential(0.033, 0.288), 4096, (0.0, 0.0, 0.0))
        .read(
            secrets.SystemRandom().randint(-50000, 50000),
            secrets.SystemRandom().randint(-50000, 50000),
            secrets.SystemRandom().uniform(0.0, 1e4),
        )
        .position()[0],
        close_to(0.0, 1e-12),
        "parked travel did not stay put on its first reading",
    )


def test_parked_moves_along_its_heading() -> None:
    """A straight run goes in the direction the robot faces."""
    heading = secrets.SystemRandom().uniform(-math.pi, math.pi)
    count = secrets.SystemRandom().randint(1, 50000)
    assert_that(
        Parked(Differential(0.033, 0.288), 4096, (0.0, 0.0, heading))
        .read(0, 0, 1.0)
        .read(count, count, 1.02)
        .position()[1],
        close_to(count * 2 * math.pi / 4096 * 0.033 * math.sin(heading), 1e-9),
        "straight counts did not move the robot along its heading",
    )


def test_parked_counts_from_the_last_reading() -> None:
    """Reading the same counts again leaves the position where it was."""
    left = secrets.SystemRandom().randint(-50000, 50000)
    right = secrets.SystemRandom().randint(-50000, 50000)
    odometry = (
        Parked(Differential(0.033, 0.288), 4096, (0.0, 0.0, 0.0))
        .read(0, 0, 1.0)
        .read(left, right, 1.02)
    )
    assert_that(
        odometry.read(left, right, 1.04).position(),
        equal_to(odometry.position()),
        "same counts did not leave the position where it was",
    )


def test_parked_follows_the_simulated_waffle_pi() -> None:
    """Encoder odometry of a driving robot ends within a centimeter of it."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models" / "waffle_pi" / "scene.xml")
    )
    data = mujoco.MjData(model)
    data.ctrl = (
        secrets.SystemRandom().uniform(1.0, 3.0),
        secrets.SystemRandom().uniform(4.0, 6.0),
    )
    odometry: Travel = Parked(
        Differential(0.033, 0.288), 4096, (0.0, 0.0, 0.0)
    ).read(0, 0, data.time)
    for _ in range(1500):
        mujoco.mj_step(model, data)
        odometry = odometry.read(
            Simulated(data, "wheel_left_encoder", 4096).ticks(),
            Simulated(data, "wheel_right_encoder", 4096).ticks(),
            data.time,
        )
    assert_that(
        math.dist(odometry.position(), data.body("base_link").xpos[:2]),
        less_than(0.01),
        "encoder odometry did not stay within a centimeter of the robot",
    )


def test_parked_turns_its_heading_by_the_encoders() -> None:
    """Opposite counts turn the heading by the angle the wheels imply."""
    start = secrets.SystemRandom().uniform(-math.pi, math.pi)
    count = secrets.SystemRandom().randint(1, 50000)
    assert_that(
        Parked(Differential(0.033, 0.288), 4096, (0.0, 0.0, start))
        .read(0, 0, 1.0)
        .read(-count, count, 1.02)
        .heading(),
        close_to(start + 0.033 * 2 * count * 2 * math.pi / 4096 / 0.288, 1e-9),
        "heading did not turn by the angle of the encoders",
    )
