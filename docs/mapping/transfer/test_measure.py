"""Frame timing uses acquisition stamps, never the order of callbacks."""

from pathlib import Path

import pytest
from hamcrest import assert_that, equal_to

from docs.mapping.transfer.measure import first, intervals, summary, traces


def test_callbacks_cannot_be_paired_across_a_dropped_image() -> None:
    assert_that(
        intervals({73: 500, 94: 600}, {94: 3_900_600, 117: 5_000_000}),
        equal_to([3.9]),
        "a dropped image shifted the measured latency to a different stamp",
    )


def test_missing_observations_cannot_be_reported_as_zero_latency() -> None:
    assert_that(
        summary([]), equal_to({"count": 0}),
        "an empty observation window produced a latency",
    )


def test_the_tail_uses_only_the_matched_samples() -> None:
    assert_that(
        summary([0.75, 4.75, 10.75]),
        equal_to({"count": 3, "median": 4.75, "p95": 10.15}),
        "the latency summary lost coverage or misreported the tail",
    )


def test_local_delivery_cannot_borrow_the_next_frames_callback() -> None:
    assert_that(
        first({44: 500, 48: 900, 52: 70_000_000}, [920, 930, 110_000_000]),
        equal_to({48: 920}),
        "the probe attributed a late or duplicate callback to another frame",
    )


def test_a_camera_event_cannot_arrive_before_the_frame_is_rendered() -> None:
    with pytest.raises(ValueError) as error:
        intervals({597: 5003}, {597: 5001})
    assert_that(
        str(error.value), equal_to("Negative delay for stamp 597"),
        "the probe silently accepted inconsistent timestamps",
    )


def test_the_first_camera_callback_excludes_laser_and_later_consumers(tmp_path: Path) -> None:
    (tmp_path / "render.log").write_text("83 1 2 3 4 5 6 7 8 9\n")
    (tmp_path / "component.log").write_text(
        "depth_callback 83 80 37 78\ndepth_callback 83 60 37 55\n"
    )
    (tmp_path / "laser.log").write_text("depth_callback 83 50 37 47\n")
    events = traces(tmp_path)
    assert_that(
        (events["depth"], events["depth_take"], events["laser"]),
        equal_to(({83: 60}, {83: 55}, {83: 50})),
        "camera receipt included an unrelated callback",
    )


def test_local_receipt_is_timed_from_publication_in_the_container(tmp_path: Path) -> None:
    (tmp_path / "render.log").write_text("83 1 2 3 4 5 6 7 8 9\n")
    (tmp_path / "component.log").write_text(
        "rgb_intra 83 17 0 0\nrgb_local 0 23 0 0\nrgb_local 0 29 0 0\n"
    )
    events = traces(tmp_path)
    assert_that(
        (events["rgb_pub"], events["rgb"]), equal_to(({83: 17}, {83: 23})),
        "the probe lost the local handoff or counted a duplicate callback",
    )


def test_relay_keeps_dds_arrival_separate_from_local_delivery(tmp_path: Path) -> None:
    (tmp_path / "render.log").write_text("83 1 2 3 4 5 6 7 8 9\n")
    (tmp_path / "component.log").write_text(
        "rgb_callback 83 21 11 19\nrgb_intra 83 24 0 0\nrgb_local 0 31 0 0\n"
    )
    events = traces(tmp_path)
    assert_that(
        (events["rgb_pub"], events["rgb_input"], events["rgb_intra"], events["rgb"]),
        equal_to(({83: 11}, {83: 21}, {83: 24}, {83: 31})),
        "the relay hid DDS transport or counted arrival as local delivery",
    )


def test_shared_latency_includes_the_python_handoff(tmp_path: Path) -> None:
    (tmp_path / "shm").touch()
    (tmp_path / "render.log").write_text("83 1 2 3 4 5 6 7 8 9\n")
    (tmp_path / "component.log").write_text(
        "rgb_intra 83 21 0 0\nrgb_local 0 25 0 0\n"
        "depth_intra 83 31 0 0\ndepth_local 0 35 0 0\n"
    )
    events = traces(tmp_path)
    assert_that(
        (events["rgb_pub"], events["depth_pub"], events["rgb"], events["depth"]),
        equal_to(({83: 4}, {83: 8}, {83: 25}, {83: 35})),
        "the shared-memory clock skipped the transfer before local publication",
    )
