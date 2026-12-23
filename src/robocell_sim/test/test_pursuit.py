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
    stage: Stage,
    *,
    released: bool,
) -> None:
    """Stopping releases navigation only after the goal ends."""
    pursuit = Pursuit(_intent="follow", _stage=stage, _visible=True)
    withdrawn = pursuit.toggle()
    assert_that(
        (withdrawn.status().stopping(), withdrawn.status().released()),
        equal_to((not released, released)),
        "Home did not respect the remaining navigation goal",
    )


def test_follow_waiting_for_a_target_cannot_release_navigation() -> None:
    """Follow waiting for a target cannot release navigation."""
    assert_that(
        Pursuit(_intent="follow", _stage="idle", _visible=False)
        .status()
        .released(),
        equal_to(obj=False),
        "Follow did not retain control while waiting for a target",
    )


def test_pursuit_resumes_only_with_a_fresh_observation_after_target_loss() -> (
    None
):
    """Loss cancels the active goal and a fresh sighting supplies a new one."""
    lost = Pursuit(_intent="follow", _stage="active", _visible=True).sight(
        visible=False
    )
    assert_that(
        (
            lost.status().decision(),
            lost.response()
            .goal("idle")
            .sight(visible=True)
            .status()
            .decision(),
        ),
        equal_to(("cancel", "start")),
        "following did not restart after a fresh observation",
    )


def test_pursuit_doesnt_resume_after_manual_cancellation() -> None:
    """An operator cancellation wins over later target observations."""
    assert_that(
        Pursuit(_intent="follow", _stage="active", _visible=True)
        .toggle()
        .response()
        .goal("idle")
        .sight(visible=True)
        .status()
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
        .response()
        .goal("pending")
        .status()
        .decision(),
        equal_to("wait"),
        "following did not wait for Nav2 to accept the pending goal",
    )


def test_cancelled_search_cannot_restart_without_a_new_sighting() -> None:
    """Cancelled search cannot restart without a new sighting."""
    pursuit = Pursuit(_intent="follow", _stage="active", _visible=True)
    assert_that(
        pursuit.sight(visible=True)
        .seek()
        .toggle()
        .toggle()
        .seek()
        .response()
        .goal("idle")
        .status()
        .decision(),
        equal_to("wait"),
        "the cancelled search did not stay stopped",
    )


def test_reacquisition_replaces_an_active_search_with_a_follow_goal() -> None:
    """Reacquisition replaces an active search with a follow goal."""
    pursuit = Pursuit(_intent="follow", _stage="idle", _visible=False)
    found = (
        pursuit.sight(visible=True)
        .seek()
        .response()
        .goal("viewpoint")
        .sight(visible=True)
    )
    assert_that(
        (
            found.status().decision(),
            found.response().goal("arrived").status().decision(),
        ),
        equal_to(("cancel", "start")),
        "reacquisition did not switch from searching to following",
    )


def test_reaching_the_viewpoint_cannot_start_the_same_search_again() -> None:
    """Reaching the viewpoint cannot start the same search again."""
    pursuit = Pursuit(_intent="follow", _stage="idle", _visible=False)
    assert_that(
        pursuit.sight(visible=True)
        .seek()
        .response()
        .goal("arrived")
        .seek()
        .status()
        .decision(),
        equal_to("wait"),
        "the completed viewpoint action did not stay stopped",
    )


def test_late_acceptance_after_stop_cancels_before_release() -> None:
    """Cancel late acceptance before releasing navigation."""
    pursuit = Pursuit(_intent="stop", _stage="idle", _visible=True).toggle()
    stopped = pursuit.response().event("sent")[0].toggle()
    accepted = stopped.response().event("accepted")[0]
    pending = accepted.response().event("cancel")[0]
    assert_that(
        (
            pursuit.status().decision(),
            stopped.status().released(),
            accepted.status().decision(),
            pending.status().decision(),
            pending.status().released(),
            pending.response().event("canceled")[0].status().released(),
        ),
        equal_to(("start", False, "cancel", "wait", False, True)),
        "Stop did not cancel once and await the final result",
    )


@pytest.mark.parametrize(
    ("event", "report"),
    [
        ("succeeded", True),
        ("aborted", True),
        ("canceled", False),
        ("finished", False),
    ],
)
def test_a_finished_viewpoint_cannot_restart_or_repeat_a_report(
    event: Event, *, report: bool
) -> None:
    """A finished viewpoint cannot restart or repeat a report."""
    pursuit = Pursuit(_intent="follow", _stage="idle", _visible=False)
    search = pursuit.sight(visible=True).seek()
    active = search.response().event("sent")[0].response().event("accepted")[0]
    result = active.response().event(event)
    assert_that(
        (
            result[2],
            result[0].response().event(event)[2],
            result[0].seek().status().decision(),
            result[0].seek(changed=True).status().decision(),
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
    """A late viewpoint report cannot cross a restart."""
    pursuit = Pursuit(_intent="follow", _stage="viewpoint", _visible=False)
    search = pursuit.sight(visible=True).seek()
    leaving = search.sight(visible=False).response().event("cancel")[0]
    restart = leaving.toggle().toggle().sight(visible=True).seek()
    previous = restart.response().event(event)
    assert_that(
        (
            leaving.seek(changed=True).response().event(event)[2],
            previous[2],
            previous[0].status().decision(),
        ),
        equal_to((report, False, "start")),
        "Search did not isolate the late result from the next session",
    )


def test_a_replayed_rejection_cannot_unblock_a_viewpoint() -> None:
    """Report one rejection and wait for a different position."""
    pursuit = Pursuit(_intent="follow", _stage="idle", _visible=False)
    pending = pursuit.sight(visible=True).seek().response().event("sent")[0]
    result = pending.response().event("rejected")
    duplicate = result[0].response().event("rejected")
    assert_that(
        (
            result[2],
            duplicate[2],
            duplicate[0].seek().status().decision(),
            duplicate[0].seek(changed=True).status().decision(),
        ),
        equal_to((True, False, "wait", "start")),
        "Search did not report once and wait for a replacement",
    )


def test_a_rejection_cannot_invalidate_a_newer_sighting_or_session() -> None:
    """Ignore obsolete failures when the viewpoint no longer applies."""
    pursuit = Pursuit(_intent="follow", _stage="idle", _visible=False)
    pending = pursuit.sight(visible=True).seek().response().event("sent")[0]
    found = pending.sight(visible=True).response().event("rejected")
    stopped = pending.toggle()
    restart = (
        stopped.toggle().sight(visible=True).seek().response().event("rejected")
    )
    assert_that(
        (
            found[2],
            found[0].status().decision(),
            pending.response().event("rejected", changed=True)[2],
            stopped.response().event("rejected")[2],
            restart[2],
            restart[0].status().decision(),
        ),
        equal_to((False, "start", False, False, False, "start")),
        "a late rejection did not leave the newer request intact",
    )


@pytest.mark.parametrize("pending", [True, False])
def test_a_replacement_waits_for_the_previous_viewpoint_to_end(
    *, pending: bool
) -> None:
    """A moved Search goal cannot overlap an outstanding action."""
    pursuit = Pursuit(_intent="follow", _stage="idle", _visible=False)
    sent = pursuit.sight(visible=True).seek().response().event("sent")[0]
    active = sent if pending else sent.response().event("accepted")[0]
    moved = active.seek(changed=True, supersede=True)
    ready = moved.response().event("accepted")[0] if pending else moved
    leaving = ready.response().event("cancel")[0]
    assert_that(
        (
            ready.status().decision(),
            leaving.status().decision(),
            leaving.response()
            .event("canceled", changed=True)[0]
            .status()
            .decision(),
        ),
        equal_to(("cancel", "wait", "start")),
        "Search did not wait for the displaced action",
    )
