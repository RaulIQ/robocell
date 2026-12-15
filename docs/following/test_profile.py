"""Tests for recording the clock used at each end of the control loop."""

from hamcrest import assert_that, equal_to
from sensor_msgs.msg import TimeReference

from docs.following.control import Event
from docs.following.profile import busy, local, rgb


def test_rgb_event_uses_the_original_dds_source_time() -> None:
    """A later diagnostic publication must retain the camera publisher time."""
    message = TimeReference()
    message.header.stamp.sec = 43
    message.header.stamp.nanosec = 42
    message.time_ref.sec = 728
    message.time_ref.nanosec = 137
    assert_that(
        rgb(message),
        equal_to(Event("rgb", 728000000137, 43000000042)),
        "the RGB event did not retain both clock domains",
    )


def test_host_cpu_excludes_idle_wait_and_duplicate_guest_ticks() -> None:
    """Only time spent executing work counts towards host utilisation."""
    assert_that(
        busy("cpu  17 2 11 45 9 2 3 0 4 1"),
        equal_to(35),
        "host utilisation included idle time or counted a guest twice",
    )


def test_local_rgb_uses_the_matching_intra_process_publication_without_replacing_dds() -> None:
    assert_that(
        local(
            [Event("rgb", 0, 781), Event("rgb", 84, 783), Event("pose", 108, 781)],
            ["rgb_intra 781 29 0 0", "depth_intra 781 81 0 0"],
        ),
        equal_to([Event("rgb", 29, 781), Event("rgb", 84, 783), Event("pose", 108, 781)]),
        "the probe lost a source timestamp or borrowed one from another stamp",
    )


def test_local_source_time_cannot_come_from_unset_middleware_metadata() -> None:
    assert_that(
        local([Event("rgb", 431, 211)], ["rgb_intra 211 54 0 0"]),
        equal_to([Event("rgb", 54, 211)]),
        "a nonzero middleware field hid the local publication time",
    )


def test_relay_cannot_replace_the_original_rgb_publication_clock() -> None:
    assert_that(
        local(
            [Event("rgb", 0, 781)],
            ["rgb_callback 781 113 97 108", "rgb_intra 781 117 0 0"],
        ),
        equal_to([Event("rgb", 97, 781)]),
        "the relay excluded DDS delivery from the RGB latency",
    )


def test_relay_clocks_apply_only_to_the_forwarded_rgb_stamp() -> None:
    assert_that(
        local([Event("rgb", 0, 71), Event("pose", 67, 71)], [], [(71, 35), (75, 54)]),
        equal_to([Event("rgb", 35, 71), Event("pose", 67, 71)]),
        "the untraced relay lost the original RGB clock or created a missing frame",
    )
