"""Tests for safe following transitions around target loss and cancellation."""

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.pursuit import Pursuit
from robocell_sim.robot.interfaces.pursuing import Event, Stage


@pytest.mark.parametrize(
    ("stage", "released"),
    [
        ("idle", True),
        ("pending", False),
        ("active", False),
        ("viewpoint", False),
        ("arrived", True),
        ("blocked", True),
    ],
)
def test_stopping_releases_navigation_only_after_the_goal_ends(
    stage: Stage, released: bool,
) -> None:
    pursuit = Pursuit(_intent="follow", _stage=stage, _visible=True)
    withdrawn = pursuit.toggle()
    assert_that(
        (withdrawn.stopping(), withdrawn.released()),
        equal_to((not released, released)),
        "Home did not respect the remaining navigation goal",
    )


def test_follow_waiting_for_a_target_cannot_release_navigation() -> None:
    assert_that(
        Pursuit(_intent="follow", _stage="idle", _visible=False).released(),
        equal_to(False),
        "Follow relinquished navigation while waiting for a target",
    )


def test_pursuit_resumes_only_with_a_fresh_observation_after_target_loss() -> (
    None
):
    """Loss cancels the active goal and a fresh sighting supplies a new one."""
    lost = Pursuit(_intent="follow", _stage="active", _visible=True).sight(
        visible=False
    )
    assert_that(
        (lost.decision(), lost.goal("idle").sight(visible=True).decision()),
        equal_to(("cancel", "start")),
        "following did not restart after a fresh observation",
    )


def test_pursuit_doesnt_resume_after_manual_cancellation() -> None:
    """An operator cancellation wins over later target observations."""
    assert_that(
        Pursuit(_intent="follow", _stage="active", _visible=True)
        .toggle()
        .goal("idle")
        .sight(visible=True)
        .decision(),
        equal_to("wait"),
        "following did not stay idle after manual cancellation",
    )


def test_pursuit_doesnt_start_duplicates_while_nav2_accepts_a_goal() -> None:
    """Repeated observations cannot submit duplicate goals during startup."""
    assert_that(
        Pursuit(_intent="stop", _stage="idle", _visible=False)
        .toggle()
        .sight(visible=True)
        .goal("pending")
        .decision(),
        equal_to("wait"),
        "following did not wait for Nav2 to accept the pending goal",
    )


def test_cancelled_search_cannot_restart_without_a_new_sighting() -> None:
    pursuit = Pursuit(_intent="follow", _stage="active", _visible=True)
    assert_that(
        pursuit.sight(visible=True).seek().toggle().toggle().seek().goal("idle").decision(),
        equal_to("wait"),
        "an old search resumed after cancellation",
    )


def test_reacquisition_replaces_an_active_search_with_a_follow_goal() -> None:
    pursuit = Pursuit(_intent="follow", _stage="idle", _visible=False)
    found = pursuit.sight(visible=True).seek().goal("viewpoint").sight(visible=True)
    assert_that(
        (found.decision(), found.goal("arrived").decision()),
        equal_to(("cancel", "start")),
        "reacquisition left the viewpoint active or failed to start following",
    )


def test_reaching_the_viewpoint_cannot_start_the_same_search_again() -> None:
    pursuit = Pursuit(_intent="follow", _stage="idle", _visible=False)
    assert_that(
        pursuit.sight(visible=True).seek().goal("arrived").seek().decision(),
        equal_to("wait"),
        "reaching the viewpoint relaunched the completed action",
    )


def test_late_acceptance_after_stop_cancels_once_before_releasing_navigation() -> None:
    pursuit = Pursuit(_intent="stop", _stage="idle", _visible=True).toggle()
    stopped = pursuit.event("sent").pursuit.toggle()
    accepted = stopped.event("accepted").pursuit
    pending = accepted.event("cancel").pursuit
    assert_that(
        (
            pursuit.decision(),
            stopped.released(),
            accepted.decision(),
            pending.decision(),
            pending.released(),
            pending.event("canceled").pursuit.released(),
        ),
        equal_to(("start", False, "cancel", "wait", False, True)),
        "Stop did not cancel late acceptance once and wait for the final result",
    )


@pytest.mark.parametrize(
    ("event", "report"),
    [("succeeded", True), ("aborted", True), ("canceled", False), ("finished", False)],
)
def test_a_finished_viewpoint_cannot_restart_or_repeat_a_report(
    event: Event, *, report: bool
) -> None:
    pursuit = Pursuit(_intent="follow", _stage="idle", _visible=False)
    search = pursuit.sight(visible=True).seek()
    active = search.event("sent").pursuit.event("accepted").pursuit
    result = active.event(event)
    assert_that(
        (
            result.report,
            result.pursuit.event(event).report,
            result.pursuit.seek().decision(),
            result.pursuit.seek(changed=True).decision(),
        ),
        equal_to((report, False, "wait", "start")),
        "Search did not report once and wait for a different viewpoint",
    )


@pytest.mark.parametrize(
    ("event", "report"),
    [("succeeded", True), ("aborted", True), ("canceled", False)],
)
def test_a_late_viewpoint_report_cannot_cross_a_restart(
    event: Event, *, report: bool
) -> None:
    pursuit = Pursuit(_intent="follow", _stage="viewpoint", _visible=False)
    search = pursuit.sight(visible=True).seek()
    leaving = search.sight(visible=False).event("cancel").pursuit
    restart = leaving.toggle().toggle().sight(visible=True).seek()
    previous = restart.event(event)
    assert_that(
        (
            leaving.seek(changed=True).event(event).report,
            previous.report,
            previous.pursuit.decision(),
        ),
        equal_to((report, False, "start")),
        "Search did not isolate the late result from the next session",
    )


def test_a_replayed_rejection_cannot_unblock_a_viewpoint() -> None:
    """Report one rejection and wait for a different position."""
    pursuit = Pursuit(_intent="follow", _stage="idle", _visible=False)
    pending = pursuit.sight(visible=True).seek().event("sent").pursuit
    result = pending.event("rejected")
    duplicate = result.pursuit.event("rejected")
    assert_that(
        (
            result.report,
            duplicate.report,
            duplicate.pursuit.seek().decision(),
            duplicate.pursuit.seek(changed=True).decision(),
        ),
        equal_to((True, False, "wait", "start")),
        "Search did not report once and wait for a replacement",
    )


def test_a_rejection_cannot_invalidate_a_newer_sighting_or_session() -> None:
    """Ignore obsolete failures when the viewpoint no longer applies."""
    pursuit = Pursuit(_intent="follow", _stage="idle", _visible=False)
    pending = pursuit.sight(visible=True).seek().event("sent").pursuit
    found = pending.sight(visible=True).event("rejected")
    stopped = pending.toggle()
    restart = stopped.toggle().sight(visible=True).seek().event("rejected")
    assert_that(
        (
            found.report,
            found.pursuit.decision(),
            pending.event("rejected", changed=True).report,
            stopped.event("rejected").report,
            restart.report,
            restart.pursuit.decision(),
        ),
        equal_to((False, "start", False, False, False, "start")),
        "a late rejection did not leave the newer request intact",
    )
