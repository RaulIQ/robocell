"""Navigation handover independent of the action transport."""

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.pursuit import Pursuit
from robocell_sim.robot.implementations.following.returning import Return
from robocell_sim.robot.implementations.following.trip import Trip
from robocell_sim.robot.interfaces.coordinating import Change, Coordinating


def test_home_waits_for_late_acceptance_and_the_final_follow_result() -> None:
    """Home waits for late acceptance and the final follow result."""
    pursuit = Pursuit(_intent="follow", _stage="pending", _visible=True)
    trip, handover = Trip(Return()).change(
        "home", fresh=True, released=pursuit.status().released()
    )
    accepted = pursuit.toggle().response().goal("active")
    pending, waiting = trip.change(
        "refresh", fresh=True, released=accepted.status().released()
    )
    ended = accepted.response().goal("idle")
    start, action = pending.change(
        "refresh", fresh=True, released=ended.status().released()
    )
    sent = start.goal("sent", "returning")
    _, repeated = sent.change("refresh", fresh=True, released=True)
    assert_that(
        (handover, accepted.status().decision(), waiting, action, repeated),
        equal_to(("stop", "cancel", "wait", "start", "wait")),
        "Home did not wait for Follow to stop or started more than once",
    )


@pytest.mark.parametrize("event", ["stop", "home", "failed", "refresh"])
def test_a_withdrawn_handover_cannot_resume_after_follow_releases(
    event: Change,
) -> None:
    """A withdrawn handover cannot resume after follow releases."""
    trip, _ = Trip(Return()).change("home", fresh=True, released=False)
    withdrawn, _ = trip.change(event, fresh=event != "refresh", released=False)
    _, action = withdrawn.change("ready", fresh=True, released=True)
    assert_that(
        action,
        equal_to("wait"),
        "Home did not stay stopped after Follow ended",
    )


def test_home_cannot_interrupt_follow_without_a_map() -> None:
    """Home cannot interrupt follow without a map."""
    _, action = Trip(Return()).change("home", fresh=False, released=False)
    assert_that(
        action,
        equal_to("wait"),
        "Home did not leave Follow in control without a fresh map",
    )


def test_recovery_cannot_start_home_before_the_viewpoint_releases() -> None:
    """Recovery cannot start home before the viewpoint releases."""
    trip, _ = Trip(Return()).change("home", fresh=True, released=False)
    paused, _ = trip.change("recovering", fresh=True, released=False)
    ready, waiting = paused.change("ready", fresh=True, released=False)
    _, released = ready.change("refresh", fresh=True, released=True)
    assert_that(
        (waiting, released),
        equal_to(("wait", "start")),
        "Home did not wait for the viewpoint and successful recovery",
    )


def test_the_home_request_keeps_its_decision_after_goal_acceptance() -> None:
    """Preserve the request while observing the next transition."""
    trip: Coordinating = Trip(Return())
    request, action = trip.change("home", fresh=True, released=True)
    _, handover = request.status()
    accepted = request.goal("sent", "returning").goal("accepted", "active")
    home, event = accepted.status()
    assert_that(
        (action, handover, event, home.busy()),
        equal_to(("stop", "waiting", "active", True)),
        "Home did not keep its original handover and latest goal status",
    )
