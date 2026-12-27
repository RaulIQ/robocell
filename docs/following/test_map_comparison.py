"""Keep visual evidence on the original timeline."""

from hamcrest import assert_that, equal_to

from docs.following.map_comparison import events


def test_a_rejected_route_is_never_labelled_as_a_forecast() -> None:
    reports = [
        {"stamp_ns": 5_000_000_000, "reason": "unsafe", "path": []},
        {"stamp_ns": 6_000_000_000, "reason": "passage", "path": [[1, 2]]},
    ]
    assert_that(
        events(1.0, {"capture_s": 2.0, "fresh_s": 4.5}, reports, [], []),
        equal_to([
            (1.9, "Before loss"), (2.0, "Last capture"), (2.5, "Freshness limit"),
            (4.0, "Unsafe path"), (4.5, "Fresh ID 0"),
        ]),
        "A post-return path leaked into the prediction snapshots",
    )
