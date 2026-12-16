"""Navigation handover independent of the action transport."""

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.pursuit import Pursuit
from robocell_sim.robot.implementations.following.returning import Return
from robocell_sim.robot.implementations.following.trip import Trip
from robocell_sim.robot.interfaces.coordinating import Change


def test_home_waits_for_late_acceptance_and_the_final_follow_result() -> None:
    pursuit = Pursuit(_intent="follow", _stage="pending", _visible=True)
    trip = Trip(Return()).change("home", fresh=True, released=pursuit.released())
    accepted = pursuit.toggle().goal("active")
    pending = trip.change("refresh", fresh=True, released=accepted.released())
    ended = accepted.goal("idle")
    start = pending.change("refresh", fresh=True, released=ended.released())
    sent = start.goal("sent", "returning")
    assert_that(
        (
            trip.action,
            accepted.decision(),
            pending.action,
            start.action,
            sent.change("refresh", fresh=True, released=True).action,
        ),
        equal_to(("stop", "cancel", "wait", "start", "wait")),
        "Home did not wait for Follow to stop or started more than once",
    )


@pytest.mark.parametrize("event", ["stop", "home", "failed", "refresh"])
def test_a_withdrawn_handover_cannot_resume_after_follow_releases(event: Change) -> None:
    trip = Trip(Return()).change("home", fresh=True, released=False)
    withdrawn = trip.change(event, fresh=event != "refresh", released=False)
    assert_that(
        withdrawn.change("ready", fresh=True, released=True).action,
        equal_to("wait"),
        "Home did not stay stopped after Follow ended",
    )


def test_home_cannot_interrupt_follow_without_a_map() -> None:
    assert_that(
        Trip(Return()).change("home", fresh=False, released=False).action,
        equal_to("wait"),
        "Home did not leave Follow in control without a fresh map",
    )


def test_recovery_cannot_start_home_before_the_viewpoint_releases() -> None:
    trip = Trip(Return()).change("home", fresh=True, released=False)
    paused = trip.change("recovering", fresh=True, released=False)
    ready = paused.change("ready", fresh=True, released=False)
    assert_that(
        (ready.action, ready.change("refresh", fresh=True, released=True).action),
        equal_to(("wait", "start")),
        "Home did not wait for the viewpoint and successful recovery",
    )
