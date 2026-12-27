"""Physical correspondence of Lite layouts and the native workshop."""

from __future__ import annotations

from dataclasses import replace
from math import cos, pi, radians, sin, tan, tau
from pathlib import Path

import mujoco
import pytest
from hamcrest import assert_that, close_to, equal_to
from robocell_sim.ros.implementations.physics.contacts import Contacts
from robocell_sim.ros.messages import String
from test.kept import Kept

try:
    from robocell_lite import contracts as c

    from docs.following.transfer.scene import Scene
except ModuleNotFoundError as error:
    if error.name != "robocell_lite":
        raise
    pytestmark = pytest.mark.skip(reason="Optional RoboCell Lite is absent")


@pytest.fixture
def layout() -> c.Scene:
    """Place two non-axis-aligned bodies inside a translated grid."""
    return c.Scene(
        c.Grid(c.Point(-2.3, -1.7), 96, 82, 0.05),
        (
            c.Wall(c.Point(1.7, 1.8), c.Point(-0.7, 0.8)),
            c.Wall(c.Point(1.7, 1.8), c.Point(1.7, -1.3)),
        ),
        c.Robot(
            c.Pose(-0.6, -0.3, 0.2),
            0.2,
            c.Limits(0.26, 1.2, 1.6),
            c.Limits(1.8, 2.5, 3.2),
        ),
        c.Target(c.Pose(0.9, 0.1, -0.6), 0.07, c.Marker("blue", pi, tau), ()),
    )


@pytest.fixture
def workshop() -> Scene:
    """Use the Waffle Pi, floor and ArUco assets from the checkout."""
    return Scene(
        Path(__file__).parents[3] / "src/robocell_sim/models/waffle_pi"
    )


def test_reversed_diagonal_keeps_its_endpoints(
    workshop: Scene, layout: c.Scene
) -> None:
    """Project the local long axis through the compiled wall transform."""
    model, data, _ = workshop(layout)
    wall = data.geom("wall_0")
    half = model.geom("wall_0").size[0] * wall.xmat.reshape(3, 3)[:, 0]
    assert_that(
        (*(wall.xpos - half), *(wall.xpos + half), *model.geom("wall_0").size),
        equal_to(
            pytest.approx((1.7, 1.8, 0.25, -0.7, 0.8, 0.25, 1.3, 0.001, 0.25))
        ),
        "the wall box did not follow its directed centreline",
    )


def test_both_bodies_start_in_the_scene_frame(
    workshop: Scene, layout: c.Scene
) -> None:
    """Read both world transforms immediately after placement."""
    _, data, cube = workshop(layout)
    body = data.body("base_link")
    assert_that(
        (*body.xpos, *body.xquat, *cube.pose(), *data.body("follow_cube").xpos),
        equal_to(
            pytest.approx(
                (
                    -0.6,
                    -0.3,
                    0.01,
                    cos(0.1),
                    0,
                    0,
                    sin(0.1),
                    0.9,
                    0.1,
                    -0.6,
                    0.9,
                    0.1,
                    0.05,
                )
            )
        ),
        "the workshop did not place the bodies at their requested poses",
    )


def test_cube_bounds_cover_the_translated_grid(
    workshop: Scene, layout: c.Scene
) -> None:
    """The production target reads clipping limits from the model."""
    model, _, _ = workshop(layout)
    assert_that(
        tuple(model.numeric("prop_bounds").data),
        equal_to(pytest.approx((-2.3, 2.5, -1.7, 2.4))),
        "the target bounds did not span the grid",
    )


def test_a_second_trial_starts_with_fresh_physics(
    workshop: Scene, layout: c.Scene
) -> None:
    """Leave commands in the first simulation before starting the next."""
    model, data, cube = workshop(layout)
    cube.move((0.23, -0.31), 0.1)
    data.ctrl[:] = 1.5
    mujoco.mj_step(model, data)
    _, fresh, target = workshop(layout)
    assert_that(
        (fresh.time, *fresh.ctrl, *target.pose()),
        equal_to(pytest.approx((0, 0, 0, 0.9, 0.1, -0.6))),
        "the second trial did not reset the clock, drives and target",
    )


@pytest.mark.parametrize(
    ("position", "identity"),
    [((1.7, -0.1), "wall_1"), ((0.9, 0.1), "follow_cube")],
)
def test_native_contacts_identify_the_struck_body(
    workshop: Scene,
    layout: c.Scene,
    position: tuple[float, float],
    identity: str,
) -> None:
    """The evaluator receives names from physical contacts."""
    model, data, _ = workshop(layout)
    data.qpos[:2] = position
    mujoco.mj_forward(model, data)
    messages: list[String] = []
    Contacts(model, data, Kept(messages.append)).publish()
    assert_that(
        messages,
        equal_to([String(data=identity)]),
        "the contact stream did not preserve the obstacle identity",
    )


def test_the_four_markers_are_visual_only(
    workshop: Scene, layout: c.Scene
) -> None:
    """Only the cube box can collide with the robot."""
    model, _, _ = workshop(layout)
    faces = [
        model.geom(f"follow_marker{side}")
        for side in ("", "_back", "_left", "_right")
    ]
    assert_that(
        [(face.contype.item(), face.conaffinity.item()) for face in faces],
        equal_to([(0, 0)] * 4),
        "the marker meshes did not stay outside the contact model",
    )


def test_depth_camera_can_see_the_floor(
    workshop: Scene, layout: c.Scene
) -> None:
    """The bottom ray intersects the ground before the far wall."""
    model, data, _ = workshop(layout)
    with mujoco.Renderer(model, 90, 160) as camera:
        camera.enable_depth_rendering()
        camera.update_scene(data, camera="camera_depth")
        depth = camera.render()
    assert_that(
        float(depth[-1, 80]),
        close_to(0.103 / (89 / 90 * tan(radians(20))), 0.0001),
        "the nearest visible floor did not match the depth camera mount",
    )


@pytest.mark.parametrize(("name", "fov"), [("red", tau), ("blue", pi)])
def test_unrepresentable_markers_are_rejected(
    workshop: Scene, layout: c.Scene, name: str, fov: float
) -> None:
    """Reject markers the native ArUco cube cannot represent."""
    target = replace(layout()["target"], _marker=c.Marker(name, pi, fov))
    with pytest.raises(ValueError, match="marker"):
        workshop(replace(layout, _target=target))
