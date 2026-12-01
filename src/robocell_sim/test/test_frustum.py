"""Tests for the RGB camera field-of-view overlay."""

import mujoco
import numpy as np
from hamcrest import assert_that, equal_to
from robocell_sim.display.implementations.camera.frustum import Frustum


def test_frustum_ends_at_the_camera_image_corners() -> None:
    """The far rectangle uses the camera pose and image aspect ratio."""
    model = mujoco.MjModel.from_xml_string("""
        <mujoco>
          <worldbody>
            <camera name="rgb" pos="1 2 3" xyaxes="0 -1 0 0 0 1"
                    fovy="90" resolution="320 160"/>
          </worldbody>
        </mujoco>
    """)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    scene = mujoco.MjvScene(model, 8)
    Frustum(data, "rgb", 2.0).paint(scene)
    assert_that(
        (
            scene.ngeom,
            np.round(scene.geoms[0].pos, 6).tolist(),
            np.round(scene.geoms[4].pos, 6).tolist(),
        ),
        equal_to((8, [1.0, 2.0, 3.0], [3.0, 6.0, 1.0])),
        "the overlay did not follow the camera pose and image corners",
    )


def test_frustum_respects_the_remaining_scene_capacity() -> None:
    """A full viewer scene cannot receive extra camera lines."""
    model = mujoco.MjModel.from_xml_string("""
        <mujoco>
          <worldbody>
            <camera name="rgb" fovy="60" resolution="640 480"/>
          </worldbody>
        </mujoco>
    """)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    scene = mujoco.MjvScene(model, 4)
    scene.ngeom = 3
    Frustum(data, "rgb", 3.0).paint(scene)
    assert_that(scene.ngeom, equal_to(4), "the overlay overflowed the viewer scene")
