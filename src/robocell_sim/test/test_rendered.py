"""Tests for the camera rendered by MuJoCo."""

import math
import secrets
from pathlib import Path

import mujoco
import numpy as np
import numpy.typing as npt
from hamcrest import assert_that, close_to, equal_to
from robocell_sim.hardware.implementations.camera.paired import Paired
from robocell_sim.hardware.implementations.camera.rendered import Rendered


def test_rendered_shoots_at_the_renderer_resolution() -> None:
    """A shot is an RGB image as tall and wide as the renderer."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models" / "waffle_pi" / "scene.xml")
    )
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    height = secrets.SystemRandom().randint(48, 480)
    width = secrets.SystemRandom().randint(64, 640)
    assert_that(
        Rendered(mujoco.Renderer(model, height, width), data, "camera_rgb")
        .shot()
        .shape,
        equal_to((height, width, 3)),
        "shot did not match the renderer resolution",
    )


def test_rendered_follows_the_robot_as_it_turns() -> None:
    """A shot after the robot turns differs from the shot before."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models" / "waffle_pi" / "scene.xml")
    )
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    camera = Rendered(mujoco.Renderer(model, 120, 160), data, "camera_rgb")
    before = camera.shot()
    mujoco.mju_axisAngle2Quat(
        data.joint("base").qpos[3:],
        np.array([0.0, 0.0, 1.0]),
        secrets.SystemRandom().uniform(math.pi / 4, math.pi),
    )
    mujoco.mj_forward(model, data)
    assert_that(
        np.array_equal(camera.shot(), before),
        equal_to(obj=False),
        "shot did not change after the robot turned",
    )


def test_rendered_measures_the_front_of_the_low_pallet_in_meters() -> None:
    """A pixel below the optical axis sees the pallet at its known depth."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models" / "waffle_pi" / "workshop.xml")
    )
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("start").id)
    mujoco.mj_forward(model, data)
    with mujoco.Renderer(model, 120, 160) as renderer:
        _, depth = Paired(
            Rendered(renderer, data, "camera_rgb"), renderer, data
        ).frame()
    assert_that(
        float(depth[88, 80]),
        close_to(
            float(
                data.geom("pallet").xpos[1]
                - model.geom("pallet").size[1]
                - data.camera("camera_depth").xpos[1]
            ),
            1e-4,
        ),
        "depth did not measure the front of the low pallet in meters",
    )


def test_rendered_uses_full_hd_color_and_hd_depth() -> None:
    """The camera profile supplies distinct native render sizes."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models" / "waffle_pi" / "workshop.xml")
    )
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    width, height = model.cam_resolution[model.camera("camera_rgb").id]
    columns, rows = model.cam_resolution[model.camera("camera_depth").id]
    with (
        mujoco.Renderer(model, int(height), int(width)) as renderer,
        mujoco.Renderer(model, int(rows), int(columns)) as sensor,
    ):
        color, depth = Paired(
            Rendered(renderer, data, "camera_rgb"), sensor, data
        ).frame()
    assert_that(
        (color.shape, depth.shape),
        equal_to(((1080, 1920, 3), (720, 1280))),
        "camera did not render full HD color and HD depth",
    )


def test_landmarks_change_both_rgb_and_depth() -> None:
    """The northern staircase is visible to both camera modalities."""
    root = Path(__file__).parents[1] / "models" / "waffle_pi"

    def frame(
        name: str,
    ) -> tuple[npt.NDArray[np.uint8], npt.NDArray[np.float32]]:
        model = mujoco.MjModel.from_xml_path(str(root / name))
        data = mujoco.MjData(model)
        mujoco.mj_resetDataKeyframe(model, data, model.key("start").id)
        data.qpos[:3] = (0.0, 0.0, 0.01)
        mujoco.mj_forward(model, data)
        with (
            mujoco.Renderer(model, 120, 160) as renderer,
            mujoco.Renderer(model, 120, 160) as sensor,
        ):
            color, depth = Paired(
                Rendered(renderer, data, "camera_rgb"), sensor, data
            ).frame()
            return color.copy(), depth.copy()

    color, depth = frame("workshop.xml")
    marked_color, marked_depth = frame("workshop_landmarks.xml")
    assert_that(
        (
            np.array_equal(color, marked_color),
            np.array_equal(depth, marked_depth),
        ),
        equal_to((False, False)),
        "the landmarks did not reach both RGB and depth",
    )
