"""Workshop scene selection and the robot's initial pose."""

import math
import secrets
from pathlib import Path

import mujoco
import pytest
from hamcrest import assert_that, close_to, equal_to, has_item, less_than
from robocell_sim.hardware.implementations.physics.scene import scene


@pytest.mark.parametrize(
    ("corridor", "corner", "landmarks", "geometry"),
    [
        (True, True, True, "corridor_inner"),
        (False, True, True, "corridor_corner"),
        (False, False, True, "landmark_west_bar"),
        (False, False, False, "wall_north"),
    ],
)
def test_scene_preserves_workshop_layout_precedence(
    *,
    corridor: bool,
    corner: bool,
    landmarks: bool,
    geometry: str,
) -> None:
    model, _ = scene(
        Path(__file__).parents[1] / "models/waffle_pi",
        0.73,
        corridor=corridor,
        corner=corner,
        landmarks=landmarks,
    )
    assert_that(
        [model.geom(index).name for index in range(model.ngeom)],
        has_item(geometry),
        "the selected workshop did not contain its expected geometry",
    )


def test_scene_restores_the_start_position_before_the_first_step() -> None:
    model, data = scene(
        Path(__file__).parents[1] / "models/waffle_pi",
        -1.37,
        corridor=False,
        corner=True,
        landmarks=False,
    )
    assert_that(
        tuple(data.qpos[:3]),
        equal_to(tuple(model.key("start").qpos[:3])),
        "the workshop did not restore the robot's start position",
    )


def test_scene_applies_the_requested_heading_before_the_first_step() -> None:
    yaw = secrets.SystemRandom().uniform(-math.pi, math.pi)
    _, data = scene(
        Path(__file__).parents[1] / "models/waffle_pi",
        yaw,
        corridor=False,
        corner=False,
        landmarks=False,
    )
    orientation = data.body("base_link").xmat
    assert_that(
        math.atan2(orientation[3], orientation[0]),
        close_to(yaw, 1e-10),
        "the initial body transform did not reflect the requested heading",
    )


def test_scan_housing_keeps_its_mass_without_emitting_measurements() -> None:
    """The passive housing loads the chassis without adding a range sensor."""
    model, _ = scene(
        Path(__file__).parents[1] / "models/waffle_pi",
        0.27,
        corridor=False,
        corner=False,
        landmarks=False,
    )
    assert_that(
        (
            model.body("base_scan").mass.item(),
            tuple(model.body("base_scan").inertia),
            mujoco.mjtSensor.mjSENS_RANGEFINDER in model.sensor_type,
        ),
        equal_to((0.114, (0.001, 0.001, 0.001), False)),
        "the housing lost its inertia or gained an active sensor",
    )


@pytest.mark.parametrize("speed", [5.5, 7.88, -5.5])
def test_depth_camera_stays_level_through_start_and_stop(speed: float) -> None:
    """A fixed optical transform requires a supported chassis while driving."""
    model, data = scene(
        Path(__file__).parents[1] / "models/waffle_pi",
        0.0,
        corridor=False,
        corner=False,
        landmarks=False,
    )
    tilt = []
    for command in (0.0, speed, 0.0):
        data.ctrl[:] = command
        for _ in range(500):
            mujoco.mj_step(model, data)
            tilt.append(abs(data.camera("camera_depth").xmat[8]))
    assert_that(
        max(tilt),
        less_than(math.sin(math.radians(0.5))),
        "the depth camera tilted more than half a degree on a flat floor",
    )


def test_the_drive_stops_within_three_centimeters_at_top_speed() -> None:
    """Bound residual travel after a stop command on the workshop floor."""
    model, data = scene(
        Path(__file__).parents[1] / "models/waffle_pi",
        0.0,
        corridor=False,
        corner=False,
        landmarks=False,
    )
    data.ctrl[:] = 7.88
    mujoco.mj_step(model, data, nstep=500)
    start = data.qpos[:2].copy()
    data.ctrl[:] = 0.0
    mujoco.mj_step(model, data, nstep=500)
    assert_that(
        math.dist(start, data.qpos[:2]),
        less_than(0.03),
        "the drive travelled too far after receiving a zero target",
    )
