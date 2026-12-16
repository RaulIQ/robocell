"""Check the verdicts for a simulated RGB-D interruption."""

from hamcrest import assert_that, has_item

from docs.following.camera_outage_metrics import Outage, Reading, measure


def test_straight_travel_cannot_pass_with_false_slip_after_reacquisition() -> None:
    assert_that(
        measure(
            Outage("straight", 2.03, 3.53, 5.94),
            [
                Reading("wheel", 4.13, 4.14, (0.127, 0.0, 7.1e-6)),
                Reading("relay", 4.13, 4.15, (0.127, 0.0, 1.0)),
                Reading("truth", 4.13, 4.14, (0.126, 0.0, 0.0)),
            ],
        )["failures"],
        has_item("straight: straight travel was classified as wheel slip"),
        "the validator ignored false slip after visual updates returned",
    )


def test_a_gap_in_the_ekf_cannot_pass_as_continuous_updates() -> None:
    assert_that(
        measure(
            Outage("turn", 7.16, 8.66, 10.1),
            [
                Reading("ekf", 7.17, 7.19, (0.0, 0.243, 0.0)),
                Reading("ekf", 8.64, 8.65, (0.0, 0.244, 0.0)),
            ],
        )["failures"],
        has_item("turn: EKF update gap exceeded 0.12 s"),
        "the validator missed a gap in the EKF stream",
    )


def test_pallet_slip_cannot_pass_without_resuming_wheel_downweighting() -> None:
    assert_that(
        measure(
            Outage("pallet", 23.13, 24.63, 26.77),
            [
                Reading("wheel", 25.11, 25.12, (0.258, 0.0, 7.1e-6)),
                Reading("relay", 25.11, 25.13, (0.258, 0.0, 7.1e-6)),
            ],
        )["failures"],
        has_item("pallet: wheel downweighting did not return after reacquisition"),
        "the validator missed the failure to resume visual slip correction",
    )


def test_visual_velocity_must_keep_a_forwarded_frame_timestamp() -> None:
    """A relay cannot replace capture time with the time of processing."""
    assert_that(
        measure(
            Outage("pallet", 23.3, 24.8, 27.0),
            [
                Reading("forwarded", 24.934, 25.04, ()),
                Reading("visual", 25.08, 25.09, (0.01, 0.0, 0.0001)),
            ],
        )["failures"],
        has_item("pallet: visual velocity lost its RGB-D capture time"),
        "the validator accepted a velocity stamped at processing time",
    )


def test_visual_time_cannot_reverse_at_reacquisition() -> None:
    """Both stamps can exist in the source yet arrive out of order."""
    assert_that(
        measure(
            Outage("pallet", 23.3, 24.8, 27.0),
            [
                Reading("forwarded", 25.002, 25.14, ()),
                Reading("forwarded", 25.08, 25.16, ()),
                Reading("visual", 25.08, 25.19, (0.0, 0.0, 0.0001)),
                Reading("visual", 25.002, 25.20, (0.16, 0.0, 0.0001)),
            ],
        )["failures"],
        has_item("pallet: visual timestamps did not increase"),
        "the validator missed a backwards timestamp",
    )
