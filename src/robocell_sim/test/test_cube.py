"""Tests for moving a simulated target independently of the robot."""

from math import pi
from pathlib import Path

import cv2
import mujoco
from hamcrest import assert_that, close_to, equal_to
from robocell_sim.hardware.implementations.camera.rendered import Rendered
from robocell_sim.hardware.implementations.physics.cube import Cube


def test_cube_moves_forward_along_its_heading() -> None:
    """Forward input moves the cube along its own heading."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models/waffle_pi/workshop.xml")
    )
    data = mujoco.MjData(model)
    index = model.body("follow_cube").mocapid.item()
    cube = Cube(data, index, 0.05, (-0.5, -2.5, 1.5707963267948966))
    cube.place()
    start = float(data.mocap_pos[index, 1])
    cube.move((0.19, 0.0), 0.23)
    assert_that(
        float(data.mocap_pos[index, 1]) - start,
        close_to(0.0437, 1e-8),
        "the cube did not move forward along its heading",
    )


def test_cube_places_the_obstacle_at_its_own_height() -> None:
    """A taller dynamic obstacle rises by its configured center height."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models/waffle_pi/workshop.xml")
    )
    data = mujoco.MjData(model)
    index = model.body("follow_cube").mocapid.item()
    Cube(data, index, 0.17, (-0.5, -2.5, 1.5707963267948966)).place()
    assert_that(
        float(data.mocap_pos[index, 2]),
        close_to(0.17, 1e-12),
        "the cube did not use its configured center height",
    )


def test_cube_uses_its_configured_spawn() -> None:
    """Place the target deterministically before physics starts."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models/waffle_pi/workshop.xml")
    )
    data = mujoco.MjData(model)
    index = model.body("follow_cube").mocapid.item()
    Cube(data, index, 0.05, (-0.9, 0.0, 1.5707963267948966)).place()
    assert_that(
        (float(data.mocap_pos[index, 0]), float(data.mocap_pos[index, 1])),
        equal_to((-0.9, 0.0)),
        "the cube did not use its configured spawn position",
    )


def test_cube_can_cross_a_wall_for_the_unreachable_scenario() -> None:
    """Let the validation target leave the workshop."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models/waffle_pi/workshop.xml")
    )
    data = mujoco.MjData(model)
    index = model.body("follow_cube").mocapid.item()
    cube = Cube(data, index, 0.2, (2.85, -2.5, 0.0))
    cube.place()
    cube.move((0.26, 0.0), 1.0)
    assert_that(
        float(data.mocap_pos[index, 0]),
        close_to(3.11, 1e-8),
        "the target could not cross the workshop wall",
    )


def test_cube_can_drive_through_the_u_shaped_corridor() -> None:
    """The cube can reach the far end of the corridor and come back inside."""
    model = mujoco.MjModel.from_xml_path(
        str(
            Path(__file__).parents[1] / "models/waffle_pi/workshop_corridor.xml"
        )
    )
    data = mujoco.MjData(model)
    cube = Cube(
        data,
        model.body("follow_cube").mocapid.item(),
        0.05,
        (-2.43, 2.4, pi / 2),
    )
    cube.place()
    route = []
    for turn, duration in ((0.0, 17.0), (-pi / 2, 24.3), (-pi / 2, 17.0)):
        cube.move((0.0, turn), 1.0)
        cube.move((0.2, 0.0), duration)
        route.append(cube.pose()[:2])
    assert_that(
        [(round(x, 2), round(y, 2)) for x, y in route],
        equal_to([(-2.43, 5.8), (2.43, 5.8), (2.43, 2.4)]),
        "the cube could not traverse the corridor and return",
    )


def test_cube_stays_within_the_original_workshop_bound() -> None:
    """The standard workshop still limits northward motion to 3.2 m."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models/waffle_pi/workshop.xml")
    )
    data = mujoco.MjData(model)
    cube = Cube(
        data,
        model.body("follow_cube").mocapid.item(),
        0.05,
        (-2.43, 2.4, pi / 2),
    )
    cube.place()
    cube.move((0.2, 0.0), 17.0)
    assert_that(
        cube.pose()[1],
        close_to(3.2, 1e-8),
        "the cube did not stay inside the workshop",
    )


def test_cube_carries_the_configured_aruco_marker() -> None:
    """The visible cube provides the marker expected by the detector."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models/waffle_pi/workshop.xml")
    )
    assert_that(
        (model.texture("aruco_0").id >= 0, model.geom("follow_marker").id >= 0),
        equal_to((True, True)),
        "the simulated cube did not carry the configured ArUco marker",
    )


def test_cube_exposes_a_readable_aruco_marker_to_the_rgb_camera() -> None:
    """A marker on the cube is readable in the rendered frame."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models/waffle_pi/workshop.xml")
    )
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    data.qpos[3:7] = (1.0, 0.0, 0.0, 0.0)
    data.mocap_pos[model.body("follow_cube").mocapid.item(), 2] = 0.05
    mujoco.mj_forward(model, data)
    image = Rendered(mujoco.Renderer(model, 1080, 1920), data, "camera_rgb")
    _, identifiers, _ = cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    ).detectMarkers(image.shot())
    assert_that(
        None if identifiers is None else identifiers.tolist(),
        equal_to([[0]]),
        "the RGB camera did not detect the cube ArUco marker",
    )
