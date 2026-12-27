"""Additional recovery measures keep the original crossing tests intact."""

from hamcrest import assert_that, equal_to

from docs.following.growing import classify, extends, interval, probe, supported


def test_a_short_detour_cannot_establish_an_outgoing_continuation() -> None:
    route = ((0, 0), (1, 0), (1, 1))
    path = [(0.8, 0), (1, 0), (1, 0.15)]
    assert_that(
        (extends(route, path), extends(route, [*path, (1, 0.32)])),
        equal_to((False, True)),
        "A short deflection did not stay distinct from a supported turn",
    )


def test_a_gap_or_withdrawal_ends_continuous_support() -> None:
    assert_that(
        list(interval([(1, True), (1.1, True), (1.3, False), (1.4, True), (2, True)], 2.2)),
        equal_to([(1, 1.3), (1.4, 1.65), (2, 2.2)]),
        "The end of support did not respect withdrawals or telemetry gaps",
    )


def test_an_exhausted_endpoint_cannot_count_as_a_moving_estimate() -> None:
    assert_that(
        [supported({"target": [1, 1], "outstanding": x}) for x in (0.0, 0.001)],
        equal_to([True, False]),
        "The endpoint did not leave the moving coverage bins",
    )


def test_outgoing_coverage_uses_distance_along_the_leg() -> None:
    assert_that(
        probe((1.0, 0.0), (1.0, -2.0)),
        equal_to((1.0, -0.3)),
        "The outgoing probe did not follow the turn",
    )


def test_a_missing_capture_match_cannot_establish_observation_only_recovery() -> None:
    assert_that(
        classify("15.960", [], 0.0, {}),
        equal_to("unmatched"),
        "Missing decision telemetry did not remain distinguishable from observation",
    )
