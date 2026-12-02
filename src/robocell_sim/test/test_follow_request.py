"""Tests for operator cancellation of target following."""

from dataclasses import dataclass
from typing import final

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.pursuit import Pursuit
from robocell_sim.robot.interfaces.pursuing import Decision, Stage
from robocell_sim.ros.implementations.command.requested import Requested
from robocell_sim.ros.messages import PoseStamped


@final
@dataclass(frozen=True)
class View:
    """Capture follow button labels."""

    labels: list[str]

    def button(self, text: str) -> None:
        self.labels.append(text)

    def status(self, text: str) -> None:
        pass

    def enabled(self, *, value: bool) -> None:
        pass


@pytest.mark.parametrize(
    ("stage", "immediate"),
    [("active", "cancel"), ("pending", "wait"), ("idle", "wait")],
)
def test_stop_cannot_restart_follow_when_the_cube_reappears(
    stage: Stage, immediate: Decision
) -> None:
    """Stop clears intent even if Nav2 has yet to accept the goal."""
    pursuit = [Pursuit(_intent="follow", _stage=stage, _visible=stage != "idle")]
    view = View([])
    decisions: list[Decision] = []
    request = Requested(
        [], pursuit, view, lambda: decisions.append(pursuit[0].decision())
    )
    request.stop()
    request.stop()
    if stage == "pending":
        pursuit[0] = pursuit[0].goal("active")
        decisions.append(pursuit[0].decision())
    pursuit[0] = pursuit[0].goal("idle")
    request.observe(PoseStamped())
    expected = (
        [immediate, "cancel", "wait"] if stage == "pending" else [immediate, "wait"]
    )
    assert_that(
        (decisions, view.labels),
        equal_to((expected, ["Follow cube"])),
        "Stop did not cancel Follow or a new sighting restarted it",
    )
