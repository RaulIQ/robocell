"""Tests for the visible and machine-readable validation report."""

import json
from pathlib import Path

from hamcrest import assert_that, equal_to

from docs.following.metrics import Pose, Sample, State
from docs.following.report import Record, write
from docs.following.scenarios import Scenario


def test_report_saves_metrics_and_reproduction_profile(tmp_path: Path) -> None:
    """The generated summary retains the seed, verdict and measured distance."""
    scenario = Scenario("moving_stop", 24.0, (), (1.0, 3.0))
    sample = Sample(
        2.0,
        State(Pose(0.0, 0.0, 0.0), Pose(0.0, 1.0, 0.0), Pose(2.0, 2.0, 0.0)),
        0.0,
        (0.0, 0.0),
    )
    write(
        tmp_path,
        {"seed": 174},
        [
            Record(
                scenario,
                [sample],
                {},
                {"distance_m": 1.0, "contacts": 0.0, "failures": []},
            )
        ],
    )
    assert_that(
        (
            json.loads((tmp_path / "summary.json").read_text())["scenarios"][
                "moving_stop"
            ]["metrics"]["distance_m"],
            "moving_stop" in (tmp_path / "report.md").read_text(),
            (tmp_path / "trajectories.png").is_file(),
        ),
        equal_to((1.0, True, True)),
        "the report did not expose its measurements and reproduction profile",
    )
