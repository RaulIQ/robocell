"""Navigation ownership during Home and localization recovery."""

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.pursuit import Pursuit
from robocell_sim.robot.implementations.following.returning import Return
from robocell_sim.robot.interfaces.pursuing import Stage
from robocell_sim.robot.interfaces.returning import Action, Event


@pytest.mark.parametrize("stage", ["pending", "active", "viewpoint"])
def test_home_waits_until_the_previous_goal_finishes(stage: Stage) -> None:
    """Hold Home until Nav2 reports the preceding result."""
    pursuit = Pursuit(_intent="follow", _stage=stage, _visible=True).toggle()
    home = Return().event("request")
    assert_that(
        (
            home.decision(released=pursuit.status().released()),
            home.decision(
                released=pursuit.response().goal("idle").status().released()
            ),
        ),
        equal_to(("wait", "start")),
        "Home did not wait for Follow or Search to relinquish navigation",
    )


@pytest.mark.parametrize(
    ("events", "decision", "busy"),
    [
        (["stop", "accepted"], "cancel", True),
        (["stop", "rejected"], "wait", False),
        (["stop", "accepted", "cancel", "finished", "ready"], "wait", False),
        (["recovering", "ready", "accepted"], "cancel", True),
        (["recovering", "rejected", "ready"], "start", True),
        (["accepted", "recovering"], "cancel", True),
        (["accepted", "recovering", "cancel", "finished"], "wait", True),
        (
            ["accepted", "recovering", "cancel", "finished", "ready"],
            "start",
            True,
        ),
        (
            ["accepted", "recovering", "cancel", "ready", "finished"],
            "start",
            True,
        ),
        (
            ["accepted", "recovering", "cancel", "failed", "ready", "finished"],
            "wait",
            False,
        ),
        (
            ["accepted", "recovering", "cancel", "stop", "finished", "ready"],
            "wait",
            False,
        ),
        (
            ["accepted", "recovering", "cancel", "succeeded", "ready"],
            "wait",
            False,
        ),
        (
            [
                "accepted",
                "recovering",
                "cancel",
                "finished",
                "ready",
                "sent",
                "ready",
            ],
            "wait",
            True,
        ),
        (["accepted", "failed", "ready"], "cancel", True),
        (["accepted", "finished", "recovering", "ready"], "wait", False),
    ],
)
def test_only_interrupted_home_can_resume_once(
    events: list[Event],
    decision: Action,
    *,
    busy: bool,
) -> None:
    """Replay recovery and action callbacks in either order."""
    home = Return().event("request").event("sent")
    for event in events:
        home = home.event(event)
    assert_that(
        (home.decision(released=True), home.busy()),
        equal_to((decision, busy)),
        "Home did not respect cancellation or localization recovery",
    )


@pytest.mark.parametrize("event", ["stop", "failed"])
def test_interrupted_queued_home_cannot_resume_after_stop_or_failure(
    event: Event,
) -> None:
    """Discard a queued return if its request becomes invalid."""
    home = (
        Return()
        .event("request")
        .event("recovering")
        .event(event)
        .event("ready")
    )
    assert_that(
        home.busy(),
        equal_to(obj=False),
        "the cancelled Home request did not release navigation",
    )
