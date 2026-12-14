"""Tests for associating frame stamps with unstamped velocity commands."""

from hamcrest import assert_that, close_to, equal_to

from docs.following.control import Event, measure


def test_reused_observation_counts_once_per_command() -> None:
    """A frame can influence more than one MPPI cycle."""
    events = [
        Event("rgb", 1100000, 71),
        Event("pose", 2300000, 71),
        Event("score", 3100000, 71),
        Event("nav", 4100000, x=0.13),
        Event("cmd", 4200000, x=0.13),
        Event("score", 69100000, 71),
        Event("nav", 70100000, x=0.19),
        Event("cmd", 70200000, x=0.19),
    ]
    assert_that(
        measure(events)["rgb_cmd_median_ms"],
        close_to(36.1, 1e-9),
        "reusing an observation did not retain the original frame time",
    )


def test_score_selects_the_consumed_frame_despite_out_of_order_delivery() -> None:
    """A newer detection can arrive while a control cycle is in progress."""
    events = [
        Event("rgb", 1000000, 5),
        Event("pose", 3000000, 5),
        Event("rgb", 4000000, 6),
        Event("pose", 5000000, 6),
        Event("cmd", 8100000, x=0.07),
        Event("score", 6000000, 5),
        Event("nav", 8000000, x=0.07),
    ]
    assert_that(
        measure(events)["rgb_cmd_median_ms"],
        equal_to(7.1),
        "the command was attributed to the wrong RGB frame",
    )


def test_a_different_mux_command_cannot_complete_a_cycle() -> None:
    """A manual override invalidates the association."""
    assert_that(
        measure(
            [
                Event("rgb", 17, 91),
                Event("pose", 18, 91),
                Event("score", 19, 91),
                Event("nav", 20, x=0.12),
                Event("cmd", 21, x=0.13),
                Event("cmd", 22, x=0.12),
            ]
        )["matched_commands"],
        equal_to(0),
        "the probe paired a later output across an override",
    )


def test_an_expired_control_cycle_cannot_match_a_command() -> None:
    """A stale score must expire by the next controller tick."""
    assert_that(
        measure(
            [
                Event("rgb", 17, 91),
                Event("pose", 18, 91),
                Event("score", 19, 91),
                Event("nav", 70000000),
                Event("cmd", 70000001),
            ]
        )["matched_commands"],
        equal_to(0),
        "the probe accepted a command beyond one 15 Hz cycle",
    )


def test_centering_uses_the_absolute_horizontal_camera_angle() -> None:
    """Horizontal displacement is relative to optical depth."""
    assert_that(
        measure([Event("camera", 55, 37, x=-0.31, z=0.31)])["centering_p95_deg"],
        equal_to(45.0),
        "the profile did not recover the horizontal bearing",
    )


def test_visibility_counts_only_matched_frames() -> None:
    """A missing RGB publication cannot inflate the detection rate."""
    assert_that(
        measure(
            [
                Event("frame", 5, 1),
                Event("frame", 6, 2),
                Event("camera", 8, 2, z=1.5),
                Event("camera", 12, 3, z=1.3),
            ]
        )["visibility_pct"],
        equal_to(50.0),
        "the detection rate included an unobserved RGB frame",
    )


def test_reacquisition_uses_the_first_camera_observation_after_loss() -> None:
    """A later loss cannot reset the original recovery timer."""
    assert_that(
        measure(
            [
                Event("camera", 100, 4, z=1.1),
                Event("loss", 200),
                Event("loss", 300),
                Event("camera", 450000200, 8, z=1.1),
            ]
        )["reacquisition_ms"],
        equal_to(450.0),
        "reacquisition did not start at the loss notification",
    )


def test_reacquisition_reports_the_longest_completed_outage() -> None:
    """An early transient cannot mask a longer loss of sight."""
    assert_that(
        measure(
            [
                Event("loss", 100),
                Event("camera", 100000100, 4, z=1.1),
                Event("loss", 200000100),
                Event("camera", 550000100, 5, z=1.1),
                Event("loss", 600000000),
            ]
        )["reacquisition_ms"],
        equal_to(350.0),
        "a short gap hid the longer outage",
    )


def test_frame_coverage_exposes_missed_rgb_samples() -> None:
    """Camera calibration identifies a frame even if the image probe lost it."""
    assert_that(
        measure(
            [
                Event("frame", 6, 8),
                Event("frame", 10, 9),
                Event("rgb", 5, 8),
                Event("camera", 13, 9, z=1.3),
            ]
        )["rgb_coverage_pct"],
        equal_to(50.0),
        "a missing RGB sample did not reduce probe coverage",
    )


def test_detection_delay_starts_at_the_matching_rgb_delivery() -> None:
    """The camera subscription and detector take separate parts of the frame time."""
    assert_that(
        measure(
            [
                Event("rgb", 1100000, 71),
                Event("received", 2200000, 71),
                Event("received", 6500000, 72),
                Event("camera", 7500000, 71, z=0.93),
            ]
        )["received_camera_median_ms"],
        close_to(5.3, 1e-9),
        "the detector delay used the wrong delivery stamp",
    )
