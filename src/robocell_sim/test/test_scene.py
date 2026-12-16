"""Workshop scene selection and the robot's initial pose."""

import math
import secrets
from pathlib import Path

import pytest
from hamcrest import assert_that, close_to, equal_to, has_item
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
    *, corridor: bool, corner: bool, landmarks: bool, geometry: str,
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
