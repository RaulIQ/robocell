"""Tests for the report that publishes the picture of the camera."""

import secrets
from pathlib import Path
from struct import pack
from typing import Any

import mujoco
from hamcrest import assert_that, close_to, equal_to
from robocell_sim.ros.implementations.camera.filmed import Filmed
from robocell_sim.ros.messages import Header, Image

from test.kept import Kept
from test.painted import Painted


def test_filmed_publishes_the_pixels_the_camera_shot() -> None:
    """The image carries every byte of the shot, row after row."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models" / "waffle_pi" / "scene.xml")
    )
    camera = Painted(
        (
            secrets.randbelow(256),
            secrets.randbelow(256),
            secrets.randbelow(256),
        ),
        (
            secrets.SystemRandom().randint(16, 640),
            secrets.SystemRandom().randint(12, 480),
        ),
    )
    messages: list[Any] = []
    Filmed(mujoco.MjData(model), camera, Kept(messages), Kept([])).publish()
    assert_that(
        bytes(messages[-1].data),
        equal_to(camera.shot().tobytes()),
        "image did not carry the pixels the camera shot",
    )


def test_filmed_publishes_the_size_of_the_shot() -> None:
    """The image is as tall and as wide as the shot."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models" / "waffle_pi" / "scene.xml")
    )
    size = (
        secrets.SystemRandom().randint(16, 640),
        secrets.SystemRandom().randint(12, 480),
    )
    messages: list[Any] = []
    Filmed(
        mujoco.MjData(model), Painted((0, 0, 0), size), Kept(messages), Kept([])
    ).publish()
    assert_that(
        (messages[-1].width, messages[-1].height),
        equal_to(size),
        "image did not match the size of the shot",
    )


def test_filmed_packs_three_bytes_per_pixel_in_a_row() -> None:
    """Each row of the image spans three bytes for every pixel in it."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models" / "waffle_pi" / "scene.xml")
    )
    width = secrets.SystemRandom().randint(16, 640)
    messages: list[Any] = []
    Filmed(
        mujoco.MjData(model),
        Painted((0, 0, 0), (width, 48)),
        Kept(messages),
        Kept([]),
    ).publish()
    assert_that(
        messages[-1].step,
        equal_to(width * 3),
        "image did not pack three bytes per pixel in a row",
    )


def test_filmed_encodes_the_picture_as_rgb() -> None:
    """The image names its bytes red, green and blue, in that order."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models" / "waffle_pi" / "scene.xml")
    )
    messages: list[Any] = []
    Filmed(
        mujoco.MjData(model),
        Painted((9, 99, 199), (64, 48)),
        Kept(messages),
        Kept([]),
    ).publish()
    assert_that(
        messages[-1].encoding,
        equal_to("rgb8"),
        "image did not encode the picture as rgb8",
    )


def test_filmed_places_the_picture_in_the_optical_frame() -> None:
    """The image lies in the optical frame of the camera in the URDF."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models" / "waffle_pi" / "scene.xml")
    )
    messages: list[Any] = []
    Filmed(
        mujoco.MjData(model),
        Painted((9, 99, 199), (64, 48)),
        Kept(messages),
        Kept([]),
    ).publish()
    assert_that(
        messages[-1].header.frame_id,
        equal_to("camera_rgb_optical_frame"),
        "image did not lie in the optical frame of the camera",
    )


def test_filmed_stamps_the_picture_with_the_simulated_time() -> None:
    """The image carries the time of the simulation it publishes."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models" / "waffle_pi" / "scene.xml")
    )
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=secrets.SystemRandom().randint(2, 900))
    messages: list[Any] = []
    Filmed(
        data, Painted((9, 99, 199), (64, 48)), Kept(messages), Kept([])
    ).publish()
    assert_that(
        messages[-1].header.stamp.sec
        + messages[-1].header.stamp.nanosec * 1e-9,
        close_to(data.time, 1e-9),
        "image did not carry the simulated time",
    )


def test_filmed_publishes_depth_in_its_own_frame_at_the_rgb_time() -> None:
    """The depth image carries unsigned millimeters in the depth frame."""
    model = mujoco.MjModel.from_xml_string("<mujoco/>")
    data = mujoco.MjData(model)
    data.time = 1.375
    pictures: list[Any] = []
    depths: list[Any] = []
    Filmed(
        data,
        Painted((17, 92, 153), (11, 7), 0.6254),
        Kept(pictures),
        Kept(depths),
    ).publish()
    assert_that(
        depths[-1],
        equal_to(
            Image(
                header=Header(
                    stamp=pictures[-1].header.stamp,
                    frame_id="camera_depth_optical_frame",
                ),
                width=pictures[-1].width,
                height=pictures[-1].height,
                encoding="16UC1",
                step=22,
                data=pack("<H", 625) * 77,
            )
        ),
        "depth did not carry the expected header or unsigned millimeter pixels",
    )


def test_filmed_marks_depth_below_the_d415_profile_minimum_invalid() -> None:
    """Depth closer than 240 mm is invalid in the 360p profile."""
    data = mujoco.MjData(mujoco.MjModel.from_xml_string("<mujoco/>"))
    messages: list[Any] = []
    Filmed(
        data, Painted((31, 76, 182), (9, 5), 0.239), Kept([]), Kept(messages)
    ).publish()
    assert_that(
        bytes(messages[0].data),
        equal_to(bytes(9 * 5 * 2)),
        "depth closer than the D415 minimum did not produce invalid pixels",
    )


def test_filmed_keeps_depth_inside_the_near_range() -> None:
    """The lower resolution profile keeps depth at 250 mm."""
    data = mujoco.MjData(mujoco.MjModel.from_xml_string("<mujoco/>"))
    messages: list[Any] = []
    Filmed(
        data, Painted((31, 76, 182), (9, 5), 0.25), Kept([]), Kept(messages)
    ).publish()
    assert_that(
        bytes(messages[0].data),
        equal_to(pack("<H", 250) * 45),
        "valid near depth was discarded",
    )
