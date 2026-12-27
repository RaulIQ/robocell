"""Visual distinction between travel, observation and waiting."""

from hamcrest import assert_that, equal_to

from docs.following.growing_plots import phase


def test_endpoint_telemetry_cannot_disguise_a_view_or_a_stop() -> None:
    report = {"outstanding": 0.21, "target": (1.3, 0.7)}
    assert_that(
        [
            phase(dict(report, reason=reason, action=action))
            for reason, action in (
                ("frontier", "travel"),
                ("survey", "travel"),
                ("rejected", "hold"),
            )
        ],
        equal_to(["At limit", "Observe", "Hold"]),
        "The timeline did not distinguish completed paths from active views",
    )
