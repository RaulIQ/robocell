"""Verify the U-shaped workshop extension in MuJoCo."""

from math import atan2, cos, hypot, sin
from pathlib import Path

import mujoco
import numpy as np
from hamcrest import assert_that, equal_to


def scene() -> tuple[mujoco.MjModel, mujoco.MjData]:
    """Load the corridor and initialize the robot at the workshop start."""
    model = mujoco.MjModel.from_xml_path(
        str(
            Path(__file__).parents[1] / "models/waffle_pi/workshop_corridor.xml"
        )
    )
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("start").id)
    mujoco.mj_forward(model, data)
    return model, data


def collisions(data: mujoco.MjData) -> set[str]:
    """Collect contact geometry excluding ordinary floor contact."""
    names = set()
    for index in range(data.ncon):
        contact = data.contact[index]
        pair = {
            data.model.geom(contact.geom1).name,
            data.model.geom(contact.geom2).name,
        }
        if "floor" not in pair:
            names.update(pair)
    return names


def steer(data: mujoco.MjData, dx: float, dy: float) -> None:
    """Turn toward the waypoint before advancing the wheels."""
    tolerance = 0.2
    matrix = data.xmat[data.model.body("base_link").id]
    angle = atan2(dy, dx) - atan2(matrix[3], matrix[0])
    angle = atan2(sin(angle), cos(angle))
    turn = np.clip(angle * 3, -1.5, 1.5)
    speed = min(0.22, hypot(dx, dy) * 2) if abs(angle) < tolerance else 0.0
    data.ctrl[:] = (
        (speed - 0.144 * turn) / 0.033,
        (speed + 0.144 * turn) / 0.033,
    )


def drive(data: mujoco.MjData, x: float, y: float, contacts: set[str]) -> bool:
    """Follow one leg of the route for up to eighty simulation seconds."""
    tolerance = 0.06
    deadline = data.time + 80.0
    while data.time < deadline:
        dx, dy = x - data.qpos[0], y - data.qpos[1]
        if hypot(dx, dy) < tolerance:
            return True
        steer(data, dx, dy)
        mujoco.mj_step(data.model, data, nstep=5)
        contacts.update(collisions(data))
    return False


def test_the_robot_can_drive_through_both_corridor_doors() -> None:
    """The robot can drive through both corridor doors."""
    _, data = scene()
    contacts: set[str] = set()
    route = (
        (-1.4, -2.5),
        (-1.4, -0.75),
        (-2.43, -0.75),
        (-2.43, 5.8),
        (2.43, 5.8),
        (2.43, 1.8),
    )
    reached = sum(drive(data, x, y, contacts) for x, y in route)
    assert_that(
        (reached, contacts),
        equal_to((6, set())),
        "the robot did not complete the corridor route without contact",
    )


def obstruction(data: mujoco.MjData, x: float) -> str:
    """Trace the camera ray to the cube at a given lateral position."""
    model = data.model
    camera = data.cam_xpos[model.camera("camera_rgb").id]
    direction = np.array([x, 5.8, 0.15]) - camera
    distance = np.linalg.norm(direction)
    geom = np.array([-1], dtype=np.int32)
    hit = mujoco.mj_ray(
        model,
        data,
        camera,
        direction / distance,
        None,
        flg_static=True,
        bodyexclude=model.body("base_link").id,
        geomid=geom,
    )
    return model.geom(int(geom[0])).name if 0 <= hit < distance else ""


def test_the_corridor_corner_can_hide_the_cube_from_the_camera() -> None:
    """The corridor corner can hide the cube from the camera."""
    model, data = scene()
    data.qpos[:7] = (-2.43, 3.7, 0.01, 0.7071068, 0, 0, 0.7071068)
    mujoco.mj_forward(model, data)
    assert_that(
        [obstruction(data, x) for x in (-2.43, -1.5)],
        equal_to(["", "corridor_inner"]),
        "the camera ray did not stay clear before the turn and hit the "
        "inner wall after it",
    )
