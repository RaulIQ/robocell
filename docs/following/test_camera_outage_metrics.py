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
