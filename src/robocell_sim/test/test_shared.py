"""The camera handoff retains complete ROS metadata and owned pixel bytes."""

import fcntl
import struct
from pathlib import Path

import pytest
from hamcrest import assert_that, equal_to
from rclpy.serialization import deserialize_message
from robocell_sim.ros.implementations.camera.shared import shared
from robocell_sim.ros.messages import CameraInfo, Header, Image


def test_reusing_the_rgb_buffer_cannot_change_a_published_frame(tmp_path: Path) -> None:
    picture = Image(
        header=Header(frame_id="lens"), width=2, height=1, encoding="rgb8",
        step=6, data=b"abcdef",
    )
    path = tmp_path / "rgb"
    with shared(path, 6) as topic:
        topic.publish(picture)
        picture.data[2] = 27
    data = path.read_bytes()
    generation, clock, size, pixels = struct.unpack_from("<QQII", data)
    metadata = deserialize_message(data[24:24 + size], Image)
    assert_that(
        (generation, clock > 0, metadata.header.frame_id, metadata.encoding,
         metadata.step, len(metadata.data), data[24 + size:24 + size + pixels]),
        equal_to((1, True, "lens", "rgb8", 6, 0, b"abcdef")),
        "the shared image lost its original pixels or metadata",
    )


def test_the_ring_preserves_the_last_three_calibrations(tmp_path: Path) -> None:
    path = tmp_path / "depth_info"
    with shared(path, 0) as topic:
        for width in (131, 173, 257, 347):
            topic.publish(CameraInfo(width=width, height=11))
    data = path.read_bytes()
    stride = (len(data) - 8) // 3
    widths = []
    for offset in (24, 24 + stride, 24 + 2 * stride):
        size = struct.unpack_from("<I", data, offset - 8)[0]
        widths.append(deserialize_message(data[offset:offset + size], CameraInfo).width)
    assert_that(
        widths,
        equal_to([347, 173, 257]),
        "rotation replaced a newer calibration or kept an outdated one",
    )


def test_an_oversized_frame_cannot_advance_the_generation(tmp_path: Path) -> None:
    path = tmp_path / "rgb"
    with shared(path, 4) as topic:
        with pytest.raises(ValueError):
            topic.publish(Image(width=7, step=7, height=1, data=b"abcdefg"))
    assert_that(
        struct.unpack_from("<Q", path.read_bytes())[0], equal_to(0),
        "a rejected frame became visible to the reader",
    )


def test_a_busy_reader_cannot_leave_a_partial_frame(tmp_path: Path) -> None:
    path = tmp_path / "depth_info"
    with shared(path, 0) as topic, path.open("rb") as reader:
        topic.publish(CameraInfo(width=257))
        before = path.read_bytes()
        fcntl.flock(reader, fcntl.LOCK_SH | fcntl.LOCK_NB)
        with pytest.raises(TimeoutError):
            topic.publish(CameraInfo(width=379))
    assert_that(
        path.read_bytes(), equal_to(before),
        "the writer changed a slot before the reader released it",
    )
