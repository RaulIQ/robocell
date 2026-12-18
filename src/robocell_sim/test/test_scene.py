"""Workshop scene selection and the robot's initial pose."""

import math
import secrets
from pathlib import Path

import mujoco
import pytest
from hamcrest import assert_that, close_to, equal_to, has_item, less_than
from robocell_sim.hardware.implementations.physics.scene import Scene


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
    """Scene preserves workshop layout precedence."""
    model, _ = Scene(
        Path(__file__).parents[1] / "models/waffle_pi",
        _corridor=corridor,
        _corner=corner,
        _landmarks=landmarks,
    )(0.73)
    assert_that(
        [model.geom(index).name for index in range(model.ngeom)],
        has_item(geometry),
        "the selected workshop did not contain its expected geometry",
    )


def test_scene_restores_the_start_position_before_the_first_step() -> None:
    """Scene restores the start position before the first step."""
    model, data = Scene(
        Path(__file__).parents[1] / "models/waffle_pi",
        _corridor=False,
        _corner=True,
        _landmarks=False,
    )(-1.37)
    assert_that(
        tuple(data.qpos[:3]),
        equal_to(tuple(model.key("start").qpos[:3])),
        "the workshop did not restore the robot's start position",
    )


def test_scene_applies_the_requested_heading_before_the_first_step() -> None:
    """Scene applies the requested heading before the first step."""
    yaw = secrets.SystemRandom().uniform(-math.pi, math.pi)
    _, data = Scene(
        Path(__file__).parents[1] / "models/waffle_pi",
        _corridor=False,
        _corner=False,
        _landmarks=False,
    )(yaw)
    orientation = data.body("base_link").xmat
    assert_that(
        math.atan2(orientation[3], orientation[0]),
        close_to(yaw, 1e-10),
        "the initial body transform did not reflect the requested heading",
    )


def test_scan_housing_keeps_its_mass_without_emitting_measurements() -> None:
    """The passive housing loads the chassis without adding a range sensor."""
    model, _ = Scene(
        Path(__file__).parents[1] / "models/waffle_pi",
        _corridor=False,
        _corner=False,
        _landmarks=False,
    )(0.27)
    assert_that(
        (
            model.body("base_scan").mass.item(),
            tuple(model.body("base_scan").inertia),
            mujoco.mjtSensor.mjSENS_RANGEFINDER in model.sensor_type,
        ),
        equal_to((0.114, (0.001, 0.001, 0.001), False)),
        "the housing did not retain its passive inertia",
    )


@pytest.mark.parametrize("speed", [5.5, 7.88, -5.5])
def test_depth_camera_stays_level_through_start_and_stop(speed: float) -> None:
    """A fixed optical transform requires a supported chassis while driving."""
    model, data = Scene(
        Path(__file__).parents[1] / "models/waffle_pi",
        _corridor=False,
        _corner=False,
        _landmarks=False,
    )(0.0)
    tilt = []
    for command in (0.0, speed, 0.0):
        data.ctrl[:] = command
        for _ in range(500):
            mujoco.mj_step(model, data)
            tilt.append(abs(data.camera("camera_depth").xmat[8]))
    assert_that(
        max(tilt),
        less_than(math.sin(math.radians(0.5))),
        "the camera did not stay level within half a degree",
    )


def test_the_drive_stops_within_three_centimeters_at_top_speed() -> None:
    """Bound residual travel after a stop command on the workshop floor."""
    model, data = Scene(
        Path(__file__).parents[1] / "models/waffle_pi",
        _corridor=False,
        _corner=False,
        _landmarks=False,
    )(0.0)
    data.ctrl[:] = 7.88
    mujoco.mj_step(model, data, nstep=500)
    start = data.qpos[:2].copy()
    data.ctrl[:] = 0.0
    mujoco.mj_step(model, data, nstep=500)
    assert_that(
        math.dist(start, data.qpos[:2]),
        less_than(0.03),
        "the drive did not stop within the allowed distance",
    )
