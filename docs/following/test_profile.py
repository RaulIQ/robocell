"""Tests for recording the clock used at each end of the control loop."""

from hamcrest import assert_that, equal_to
from sensor_msgs.msg import TimeReference

from docs.following.control import Event
from docs.following.profile import busy, rgb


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
