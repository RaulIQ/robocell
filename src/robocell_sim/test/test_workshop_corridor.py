"""Verify the U-shaped workshop extension in MuJoCo."""

from math import atan2, cos, hypot, sin
from pathlib import Path

import mujoco
import numpy as np
from hamcrest import assert_that, equal_to


def scene() -> tuple[mujoco.MjModel, mujoco.MjData]:
    """Load the corridor and initialize the robot at the workshop start."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models/waffle_pi/workshop_corridor.xml")
    )
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("start").id)
    mujoco.mj_forward(model, data)
    return model, data


def test_the_robot_can_drive_through_both_corridor_doors() -> None:
    model, data = scene()
    reached = []
    contacts = set()
    route = ((-1.4, -2.5), (-1.4, -0.75), (-2.43, -0.75),
             (-2.43, 5.8), (2.43, 5.8), (2.43, 1.8))
    for x, y in route:
        deadline = data.time + 80.0
        while data.time < deadline:
            dx, dy = x - data.qpos[0], y - data.qpos[1]
            if hypot(dx, dy) < 0.06:
                reached.append((x, y))
                break
            matrix = data.xmat[model.body("base_link").id]
            angle = atan2(dy, dx) - atan2(matrix[3], matrix[0])
            angle = atan2(sin(angle), cos(angle))
            turn = np.clip(angle * 3, -1.5, 1.5)
            speed = min(0.22, hypot(dx, dy) * 2) if abs(angle) < 0.2 else 0.0
            data.ctrl[:] = ((speed - 0.144 * turn) / 0.033, (speed + 0.144 * turn) / 0.033)
            mujoco.mj_step(model, data, nstep=5)
            for contact in data.contact:
                names = {model.geom(contact.geom1).name, model.geom(contact.geom2).name}
                if "floor" not in names:
                    contacts.update(names)
    assert_that(
        (len(reached), contacts), equal_to((6, set())),
        "the robot did not complete the corridor route without contact",
    )


def test_the_corridor_corner_can_hide_the_cube_from_the_camera() -> None:
    model, data = scene()
    data.qpos[:7] = (-2.43, 3.7, 0.01, 0.7071068, 0, 0, 0.7071068)
    mujoco.mj_forward(model, data)
    camera = data.cam_xpos[model.camera("camera_rgb").id]
    hits = []
    for x in (-2.43, -1.5):
        direction = np.array([x, 5.8, 0.15]) - camera
        distance = np.linalg.norm(direction)
        geom = np.array([-1], dtype=np.int32)
        hit = mujoco.mj_ray(model, data, camera, direction / distance, None, 1, model.body("base_link").id, geom)
        hits.append(model.geom(int(geom[0])).name if 0 <= hit < distance else "")
    assert_that(
        hits, equal_to(["", "corridor_inner"]),
        "the camera ray did not stay clear before the turn and hit the inner wall after it",
    )
