"""Tests for RGB-D rendering outside the physics thread."""

import math
import queue
import threading
import time
from contextlib import ExitStack
from functools import partial
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import mujoco
import numpy as np
import pytest
from hamcrest import (
    assert_that,
    close_to,
    contains_exactly,
    contains_string,
    equal_to,
    less_than,
)
from rclpy.context import Context
from rclpy.node import Node
from robocell_sim.ros.implementations.camera.capture import Capture
from robocell_sim.ros.implementations.camera.feed import Feed
from robocell_sim.ros.implementations.camera.streamed import Snapshot, Streamed
from robocell_sim.ros.implementations.wiring.sensors import Sensors
from robocell_sim.ros.implementations.wiring.wired import Wired

from test.kept import Kept


def workshop() -> mujoco.MjData:
    """Place the robot at the starting pose in the workshop."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models" / "waffle_pi" / "workshop.xml")
    )
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("start").id)
    return data


def silent(
    data: mujoco.MjData,
    frames: queue.Queue[Snapshot | tuple[()]],
    *,
    width: int = 64,
) -> Streamed:
    """Collect snapshots without rendering any images."""
    ignored = Kept(list[object]().append)
    return Streamed(
        data,
        frames,
        Capture(
            _color=Feed(_size=(width, 48), _image=ignored, _info=ignored),
            _depth=Feed(_size=(80, 60), _image=ignored, _info=ignored),
        ),
        _interactive=False,
    )


def move(data: mujoco.MjData) -> None:
    """Change each part of the simulated pose."""
    data.time = 1.25
    data.qpos[0] = 0.75
    data.qvel[0] = 0.5
    data.mocap_pos[0, 0] = 1.5
    data.mocap_quat[0, 3] = 0.25


def test_streamed_replaces_a_stale_snapshot_without_waiting() -> None:
    """A full queue yields to the newest complete state of the scene."""
    data = workshop()
    frames: queue.Queue[Snapshot | tuple[()]] = queue.Queue(maxsize=1)
    camera = silent(data, frames)
    camera.publish()
    move(data)
    camera.publish()
    snapshot = frames.get_nowait()
    assert_that(
        snapshot
        and (
            frames.qsize(),
            snapshot[0],
            np.array_equal(snapshot[2], data.qpos),
            np.array_equal(snapshot[3], data.qvel),
            np.array_equal(snapshot[4], data.mocap_pos),
            np.array_equal(snapshot[5], data.mocap_quat),
        ),
        equal_to((0, 1.25, True, True, True, True)),
        "camera did not replace the stale snapshot with the newest full state",
    )


def capture(
    pictures: list[Any], depths: list[Any], calibration: list[Any]
) -> float:
    """Render a pair and measure how long it takes to publish."""
    data = workshop()
    data.time = 1.25
    camera = Streamed(
        data,
        queue.Queue(maxsize=1),
        Capture(
            _color=Feed(
                _size=(64, 48),
                _image=Kept(pictures.append),
                _info=Kept(calibration.append),
            ),
            _depth=Feed(
                _size=(80, 60),
                _image=Kept(depths.append),
                _info=Kept(calibration.append),
            ),
        ),
        _interactive=False,
    )
    started = time.monotonic()
    with camera.streaming() as stream:
        stream.publish()
        while (not pictures or not depths) and time.monotonic() < started + 5:
            time.sleep(0.005)
    return time.monotonic() - started


def test_streamed_publishes_a_synchronized_pair_from_the_worker() -> None:
    """The worker renders both native encodings at the snapshot timestamp."""
    pictures: list[Any] = []
    depths: list[Any] = []
    calibration: list[Any] = []
    elapsed = capture(pictures, depths, calibration)
    stamp = pictures[0].header.stamp
    assert_that(
        (
            len(pictures),
            len(depths),
            [msg.header.stamp for msg in calibration],
            (pictures[0].width, pictures[0].height, pictures[0].encoding),
            (depths[0].width, depths[0].height, depths[0].encoding),
            stamp.sec + stamp.nanosec * 1e-9,
            depths[0].header.stamp,
            elapsed,
        ),
        contains_exactly(
            1,
            1,
            [stamp, stamp],
            (64, 48, "rgb8"),
            (80, 60, "16UC1"),
            close_to(1.25, 1e-9),
            stamp,
            less_than(5.0),
        ),
        "the camera did not deliver one calibrated RGB-D pair on time",
    )


def test_camera_shutdown_cannot_wait_forever_for_a_stalled_frame(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Report a camera that missed the shutdown deadline."""
    data = mujoco.MjData(mujoco.MjModel.from_xml_string("<mujoco/>"))
    camera = silent(data, queue.Queue(1))
    blocked = threading.Event()
    monkeypatch.setattr(Streamed, "show", lambda _: blocked.wait(timeout=1))
    with ExitStack() as stack:
        stack.callback(blocked.set)
        error = stack.enter_context(pytest.raises(RuntimeError))
        stack.enter_context(camera.streaming(timeout=0.05))
    assert_that(
        str(error.value),
        contains_string("Camera thread did not stop"),
        "the camera did not report the missed shutdown deadline",
    )


def test_camera_reports_an_oversized_frame_before_publication() -> None:
    """The owner sees MuJoCo reject a width beyond the framebuffer."""
    data = mujoco.MjData(mujoco.MjModel.from_xml_string("<mujoco/>"))
    camera = silent(data, queue.Queue(1), width=8192)
    with (
        pytest.raises(ValueError, match="framebuffer width 640") as error,
        camera.streaming(),
    ):
        pass
    assert_that(
        str(error.value),
        contains_string("8192"),
        "the owner did not receive the rejected frame width",
    )


def fail(frames: queue.Queue[Snapshot | tuple[()]], error: Exception) -> None:
    """Fail after the owner has signaled the end of the stream."""
    if not frames.get(timeout=2):
        raise error


def test_camera_preserves_a_failure_while_releasing_the_stream(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The owner must observe exceptions even after the last capture."""
    frames: queue.Queue[Snapshot | tuple[()]] = queue.Queue(1)
    camera = silent(workshop(), frames)
    failure = RuntimeError("Failed to release the renderer")
    monkeypatch.setattr(Streamed, "show", partial(fail, frames, failure))
    with pytest.raises(RuntimeError) as error, camera.streaming():
        pass
    assert_that(
        error.value,
        equal_to(failure),
        "the owner did not receive the original shutdown error",
    )


def render(
    closed: threading.Event,
    failure: RuntimeError,
    _model: mujoco.MjModel,
    _height: int,
    width: int,
) -> SimpleNamespace:
    """Open the color renderer but reject the wider depth stream."""
    limit = 64
    if width > limit:
        raise failure
    return SimpleNamespace(close=closed.set)


def test_camera_closes_the_first_renderer_when_the_second_fails(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Partial startup must release the acquired color context."""
    closed = threading.Event()
    failure = RuntimeError("Depth initialization failed")
    monkeypatch.setattr(mujoco, "Renderer", partial(render, closed, failure))
    camera = silent(workshop(), queue.Queue(1))
    with pytest.raises(RuntimeError) as error, camera.streaming():
        pass
    assert_that(
        (closed.is_set(), error.value),
        equal_to((True, failure)),
        "camera startup did not release color and report the depth failure",
    )


def output(
    messages: queue.Queue[tuple[str, Any]],
    _kind: object,
    name: str,
    _profile: object,
) -> Kept:
    """Identify each message by its destination on the ROS harness."""
    return Kept(lambda message: messages.put_nowait((name, message)))


def wired(
    monkeypatch: pytest.MonkeyPatch, *, interactive: bool
) -> tuple[float, dict[str, Any]]:
    """Render two different fields of view through the ROS harness."""
    data = workshop()
    (
        data.time,
        data.model.cam_resolution[data.model.camera("camera_depth").id],
    ) = 3.125, (87, 61)
    messages: queue.Queue[tuple[str, Any]] = queue.Queue()
    with Context() as context:
        node = Node("camera", context=context)
        monkeypatch.setattr(node, "create_publisher", partial(output, messages))
        camera = Sensors(data).camera(
            Wired(node), (74, 53), interactive=interactive
        )
        with camera.streaming():
            camera.publish()
            return camera.period(), dict(
                messages.get(timeout=5) for _ in range(4)
            )


def pair(topics: dict[str, Any], path: str) -> tuple[object, ...]:
    """Collect synchronized metadata at one camera endpoint."""
    image = topics[f"{path}/image_raw"]
    info = topics[f"{path}/camera_info"]
    return (
        image.encoding,
        image.width,
        image.height,
        image.header.frame_id,
        image.header.stamp.sec,
        image.header.stamp.nanosec,
        info.header == image.header,
        info.width,
        info.height,
        tuple(info.k),
    )


def matrix(width: int, height: int, degrees: float) -> tuple[float, ...]:
    """Derive the expected projection from the workshop vertical view."""
    focal = height / 2 / math.tan(math.radians(degrees) / 2)
    return (focal, 0.0, width / 2, 0.0, focal, height / 2, 0.0, 0.0, 1.0)


@pytest.mark.parametrize(
    ("interactive", "period"), [(True, 0.068), (False, 1 / 30)]
)
def test_wired_streams_keep_their_own_calibration(
    monkeypatch: pytest.MonkeyPatch, *, interactive: bool, period: float
) -> None:
    """Match the sizes and intrinsics at all four destinations."""
    interval, topics = wired(monkeypatch, interactive=interactive)
    rgb = ("rgb8", 74, 53, "camera_rgb_optical_frame", 3, 125_000_000)
    depth = ("16UC1", 87, 61, "camera_depth_optical_frame", 3, 125_000_000)
    assert_that(
        (interval, pair(topics, "/camera"), pair(topics, "/camera/depth")),
        equal_to(
            (
                period,
                (*rgb, True, 74, 53, matrix(74, 53, 42.5)),
                (*depth, True, 87, 61, matrix(87, 61, 40.0)),
            )
        ),
        "the harness did not pair images with their own lens and destination",
    )
