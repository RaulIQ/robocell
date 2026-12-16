"""Tests for RGB-D rendering outside the physics thread."""

import queue
import threading
import time
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import pytest
from hamcrest import assert_that, calling, close_to, equal_to, less_than, raises
from robocell_sim.hardware.implementations.camera.pinhole import Pinhole
from robocell_sim.ros.implementations.camera.streamed import Snapshot, Streamed

from test.kept import Kept


def test_streamed_replaces_a_stale_snapshot_without_waiting() -> None:
    """A full queue yields to the newest complete state of the scene."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models" / "waffle_pi" / "workshop.xml")
    )
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("start").id)
    frames: queue.Queue[Snapshot | None] = queue.Queue(maxsize=1)
    camera = Streamed(data, frames, (64, 48), (80, 60), Kept([]), Kept([]))
    camera.publish()
    data.time = 1.25
    data.qpos[0] = 0.75
    data.qvel[0] = 0.5
    data.mocap_pos[0, 0] = 1.5
    data.mocap_quat[0, 3] = 0.25
    camera.publish()
    snapshot = frames.get_nowait()
    assert snapshot is not None
    assert_that(
        (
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


def test_streamed_publishes_a_synchronized_pair_from_the_worker() -> None:
    """The worker renders both native encodings at the snapshot timestamp."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models" / "waffle_pi" / "workshop.xml")
    )
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("start").id)
    data.time = 1.25
    pictures: list[Any] = []
    depths: list[Any] = []
    frames: queue.Queue[Snapshot | None] = queue.Queue(maxsize=1)
    calibration: list[Any] = []
    camera = Streamed(
        data,
        frames,
        (64, 48),
        (80, 60),
        Kept(pictures),
        Kept(depths),
        (
            (Pinhole(1.0, 64, 48), Kept(calibration), "rgb"),
            (Pinhole(1.0, 80, 60), Kept(calibration), "depth"),
        ),
    )
    started = time.monotonic()
    with camera.streaming() as stream:
        stream.publish()
        deadline = started + 5
        while (not pictures or not depths) and time.monotonic() < deadline:
            time.sleep(0.005)
    assert_that(
        [msg.header.stamp for msg in calibration],
        equal_to([pictures[0].header.stamp, depths[0].header.stamp]),
        "rendered frames lost their matching calibration",
    )
    assert_that(len(pictures), equal_to(1), "worker did not publish RGB")
    assert_that(len(depths), equal_to(1), "worker did not publish depth")
    assert_that(
        (
            pictures[0].width,
            pictures[0].height,
            pictures[0].encoding,
            depths[0].width,
            depths[0].height,
            depths[0].encoding,
        ),
        equal_to((64, 48, "rgb8", 80, 60, "16UC1")),
        "worker changed the RGB-D formats or resolutions",
    )
    stamp = pictures[0].header.stamp.sec + pictures[0].header.stamp.nanosec * 1e-9
    assert_that(stamp, close_to(1.25, 1e-9), "RGB lost the snapshot time")
    assert_that(
        depths[0].header.stamp,
        equal_to(pictures[0].header.stamp),
        "RGB and depth no longer share one timestamp",
    )
    assert_that(
        time.monotonic() - started,
        less_than(5.0),
        "worker took too long to deliver the pair",
    )


def test_camera_shutdown_cannot_wait_forever_for_a_stalled_frame(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Report a camera that missed the shutdown deadline."""
    data = mujoco.MjData(mujoco.MjModel.from_xml_string("<mujoco/>"))
    camera = Streamed(
        data, queue.Queue(1), (64, 48), (80, 60), Kept([]), Kept([])
    )
    blocked = threading.Event()
    monkeypatch.setattr(Streamed, "show", lambda _: blocked.wait(timeout=1))

    def close() -> None:
        try:
            with camera.streaming(timeout=0.05):
                pass
        finally:
            blocked.set()

    assert_that(
        calling(close),
        raises(RuntimeError, "Camera thread did not stop"),
        "the camera did not report the missed shutdown deadline",
    )
